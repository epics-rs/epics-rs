//! The compiled `xia_slit.st` on `xia_slit.db`, talking to the [`Hsc1`]
//! mock through an asyn record on a `drvAsynIPPort`. The expected values
//! are the ones C xia_slit produced against the same mock and template.
//! There is one case per boundary of the state machine.
//!
//! Where the hand port these cases replace differed from C, the case
//! holds C's behaviour:
//! - A `DONE` whose first number does not scan keeps the stale `pos_a`.
//!   The hand port refused the reply.
//! - An `ERROR;` whose code does not scan keeps the previous `error` and
//!   shows that error's message, or an unknown error when that code is
//!   outside `hscErrors`. The hand port treated it as an unknown error.
//! - A move's dry read (`while (!s_sevr)` before its `M`) is skipped when the last locate's timeout left
//!   SEVR set, so a queued `DONE` for the moving axis is processed. The
//!   hand port always dropped it.
//! - The reply FIFO (`INPUT_TO_FIFO`) overwrites on wrap, so
//!   `FIFO_SIZE` replies read in one go are all lost. The hand port
//!   dropped only the oldest reply.

use crate::hsc1_mock;
use crate::hsc1_mock_rig as rig;

use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use epics_base_rs::runtime::task;
use epics_base_rs::server::database::db_access::DbSubscription;
use epics_base_rs::types::WallTime;
use epics_libcom_rs::runtime::general_time;
use fact_budget::FACT_BUDGET;
use hsc1_mock::{Hsc1, Module};
use optics_rs::snl::xia_slit::xia_slit;
use rig::{
    Held, Rig, eventually, loaded, posted, posted_at, put, put_hsc, quiet, s, said, said_upon,
    settled, v,
};

const HV: &[&str] = &["H-1", "V-1"];
const IDS: &[(&str, &str)] = &[("T:hsc1:hID", "H-1"), ("T:hsc1:vID", "V-1")];

/// What init sends to the H-1 / V-1 pair.
const BOOT_SEEN: [&str; 21] = [
    "!ALL K", "!ALL P", "!H-1 R 1", "!H-1 R 2", "!H-1 R 1", "!H-1 R 5", "!H-1 R 6", "!H-1 R 7",
    "!H-1 R 7", "!H-1 R 6", "!H-1 R 5", "!V-1 R 1", "!V-1 R 2", "!V-1 R 1", "!V-1 R 5", "!V-1 R 6",
    "!V-1 R 7", "!V-1 R 7", "!V-1 R 6", "!V-1 R 5", "!ALL P",
];

/// H-1 has blades at 1 and 2 (raw 1200 and 1600 against origin 800) and
/// limits -2..10. V-1 keeps the defaults: both blades at 0, limits -1..10.
fn h1(hsc: &Hsc1) {
    hsc.set("H-1", |m| {
        m.outer = 4800;
        m.origin = 800;
        m.a = 1200;
        m.b = 1600;
    });
}

/// Wait for init to send its last command, then give a command that should
/// not follow the time to show.
async fn booted(rig: &Rig) {
    init_sent(rig, BOOT_SEEN.len()).await;
}

/// [`booted`] for an init that sends `n` commands.
async fn init_sent(rig: &Rig, n: usize) {
    assert!(
        eventually(|| rig.hsc.seen().len() >= n).await,
        "init sent {:?}",
        rig.hsc.seen()
    );
    quiet().await;
    // What is still in the line would be read as the reply to the test's own
    // first command.
    assert!(
        eventually(|| rig.hsc.all_read()).await,
        "a reply was not read"
    );
}

/// The program on H-1 / V-1 ([`h1`], then `setup`) after init has loaded
/// H's targets.
async fn boot(setup: impl FnOnce(&Hsc1)) -> Rig {
    boot_at_site("", setup).await
}

/// [`boot`] with a site's own records.
async fn boot_at_site(site: &str, setup: impl FnOnce(&Hsc1)) -> Rig {
    let rig = rig::start_at_site(
        &xia_slit,
        "xia_slit.db",
        site,
        HV,
        |hsc| {
            h1(hsc);
            setup(hsc);
        },
        IDS,
    )
    .await;
    booted(&rig).await;
    loaded(&rig, "width").await;
    rig
}

/// The commands sent after init.
fn after_boot(rig: &Rig) -> Vec<String> {
    rig.hsc.seen()[BOOT_SEEN.len()..].to_vec()
}

/// Wait until a command starting with `prefix` has been sent after init.
/// hBusy is 1 before the move is sent, and a stop put in between drops it.
async fn out(rig: &Rig, prefix: &str) {
    assert!(
        eventually(|| after_boot(rig).iter().any(|c| c.starts_with(prefix))).await,
        "no {prefix:?} in {:?}",
        after_boot(rig)
    );
}

/// [`out`], then give a command that should not follow the time to show.
async fn sent(rig: &Rig, prefix: &str) {
    out(rig, prefix).await;
    quiet().await;
}

/// The program sent the move `mv`, then `!ALL P` until it read the axis
/// done, and nothing more. One `!ALL P` is enough, but the program reads no
/// reply to one that finds SEVR still set from the read before, as in C.
async fn moved(rig: &Rig, mv: &str) {
    settled(rig, &[("hBusy", 0.0), ("h_Busy", 0.0)]).await;
    let cmds = after_boot(rig);
    assert_eq!(cmds[..2], [mv, "!ALL P"]);
    assert!(cmds[2..].iter().all(|c| c == "!ALL P"), "{cmds:?}");
    quiet().await;
    assert_eq!(after_boot(rig), cmds);
}

#[epics_base_rs::epics_test]
async fn init_reads_the_registers_and_sets_the_limits() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|hsc| {
        hsc.set("H-1", |m| {
            m.csw = 70;
            m.step_delay = 3;
            m.backlash = 25;
        })
    })
    .await;
    assert_eq!(rig.hsc.seen(), BOOT_SEEN);
    for (pv, c) in [
        ("hStatPwrMI", 2.0),
        ("hStatLmtsBI", 1.0),
        ("hStatBanBI", 0.0),
        ("hStatEchoBI", 0.0),
        ("hStatLockBI", 0.0),
        ("hStatAliasBI", 1.0),
        ("hStatTextBI", 0.0),
        ("hStepDelayLI", 3.0),
        ("hGearBacklashLI", 25.0),
        ("vStatPwrMI", 0.0),
        ("hOuterLimitLI", 4800.0),
        ("hOriginLI", 800.0),
        ("l.LOPR", -2.0),
        ("l.HOPR", 10.0),
        ("width.LOPR", 0.0),
        ("width.HOPR", 20.0),
        ("h0.LOPR", -6.0),
        ("h0.HOPR", 6.0),
        ("t.HOPR", 10.0),
        ("lRB", 1.0),
        ("rRB", 2.0),
        ("l", 1.0),
        ("r", 2.0),
        ("width", 3.0),
        ("h0", 0.5),
        ("widthRB", 3.0),
        ("h0RB", 0.5),
        ("init", 0.0),
        ("hBusy", 0.0),
        ("h_Busy", 0.0),
        ("error", 0.0),
    ] {
        assert_eq!(v(&rig, pv), c, "{pv}");
    }
    assert_eq!(s(&rig, "port"), "T:asyn");
    assert_eq!(s(&rig, "errMsg"), "no error");
}

/// init refuses the pair: error 17 with `msg`, init stays set and nothing
/// is sent.
async fn refused(hid: &str, vid: &str, msg: &str) {
    let rig = rig::start(
        &xia_slit,
        "xia_slit.db",
        HV,
        h1,
        &[("T:hsc1:hID", hid), ("T:hsc1:vID", vid)],
    )
    .await;
    assert!(eventually(|| v(&rig, "error") == 17.0).await);
    quiet().await;
    assert_eq!(s(&rig, "errMsg"), msg);
    assert_eq!(v(&rig, "init"), 1.0);
    assert_eq!(rig.hsc.seen(), Vec::<String>::new());
}

#[epics_base_rs::epics_test]
async fn the_same_id_for_both_axes_is_refused() {
    if rig::rerun() {
        return;
    }
    refused("H-1", "H-1", "H & V IDs must be different").await;
}

#[epics_base_rs::epics_test]
async fn an_h_id_that_is_not_an_hsc_id_is_refused() {
    if rig::rerun() {
        return;
    }
    refused("Q", "V-1", "H ID not a valid HSC ID").await;
}

#[epics_base_rs::epics_test]
async fn an_empty_v_id_is_refused() {
    if rig::rerun() {
        return;
    }
    refused("H-1", "", "define V ID string").await;
}

/// xia_slit takes the bare serial-number form, which xiahsc refuses.
#[epics_base_rs::epics_test]
async fn a_bare_serial_number_id_is_taken() {
    if rig::rerun() {
        return;
    }
    let rig = rig::start(
        &xia_slit,
        "xia_slit.db",
        &["H-1", "V-1", "H1234"],
        h1,
        &[("T:hsc1:hID", "H1234"), ("T:hsc1:vID", "V-1")],
    )
    .await;
    booted(&rig).await;
    let want: Vec<String> = BOOT_SEEN
        .iter()
        .map(|c| c.replace("H-1", "H1234"))
        .collect();
    assert_eq!(rig.hsc.seen(), want);
    assert_eq!(v(&rig, "error"), 0.0);
    assert_eq!(s(&rig, "errMsg"), "no error");
    assert_eq!(v(&rig, "init"), 0.0);
}

#[epics_base_rs::epics_test]
async fn a_left_blade_move_sends_both_blades_and_polls_until_done() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    put_hsc(&rig, "l", "1.5").await;
    settled(
        &rig,
        &[
            ("lRB", 1.5),
            ("rRB", 2.0),
            ("width", 3.5),
            ("h0", 0.25),
            ("error", 0.0),
        ],
    )
    .await;
    moved(&rig, "!H-1 M 1400 1600").await;
    assert_eq!(s(&rig, "errMsg"), "no error");
}

/// hOrient right-left swaps which motor is the left blade.
#[epics_base_rs::epics_test]
async fn a_right_left_axis_swaps_the_blades() {
    if rig::rerun() {
        return;
    }
    let rig = rig::start(
        &xia_slit,
        "xia_slit.db",
        HV,
        h1,
        &[
            ("T:hsc1:hID", "H-1"),
            ("T:hsc1:vID", "V-1"),
            ("T:hsc1:hOrient", "1"),
        ],
    )
    .await;
    booted(&rig).await;
    loaded(&rig, "width").await;
    assert_eq!((v(&rig, "lRB"), v(&rig, "rRB")), (2.0, 1.0));
    put_hsc(&rig, "l", "2.5").await;
    sent(&rig, "!H-1 M ").await;
    assert_eq!(after_boot(&rig)[0], "!H-1 M 1200 1800");
    settled(&rig, &[("lRB", 2.5), ("rRB", 1.0), ("hBusy", 0.0)]).await;
}

#[epics_base_rs::epics_test]
async fn a_width_move_opens_both_blades_about_the_center() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    put_hsc(&rig, "width", "4").await;
    sent(&rig, "!H-1 M ").await;
    assert_eq!(after_boot(&rig)[0], "!H-1 M 1400 1800");
    settled(&rig, &[("l", 1.5), ("r", 2.5), ("lRB", 1.5), ("rRB", 2.5)]).await;
}

/// With the outer limit at 4000, l.HOPR is 8. A target of 9 is within the
/// record's DRVH, so it is the program that refuses it, puts the targets
/// back and sends nothing.
#[epics_base_rs::epics_test]
async fn a_move_past_the_soft_limit_is_refused() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|hsc| hsc.set("H-1", |m| m.outer = 4000)).await;
    assert_eq!(v(&rig, "l.HOPR"), 8.0);
    put_hsc(&rig, "l", "9").await;
    assert!(eventually(|| v(&rig, "error") == 15.0).await);
    settled(
        &rig,
        &[
            ("l", 1.0),
            ("width", 3.0),
            ("h0", 0.5),
            ("h_Busy", 0.0),
            ("hBusy", 0.0),
        ],
    )
    .await;
    said(&rig, "H soft limits exceeded").await;
    quiet().await;
    assert_eq!(rig.hsc.seen(), BOOT_SEEN);
}

/// From init on, every `!ALL P` is answered with `reply`, then a locate is
/// read. The result is checked against C's error, errMsg, hBusy, lRB and
/// rRB. V never goes busy and neither busy record is set.
async fn locate_reply(reply: &str, error: f64, msg: &str, h_busy: f64, l_rb: f64, r_rb: f64) {
    let rig = boot(|_| {}).await;
    rig.hsc.reply_to("!ALL P", reply);
    put_hsc(&rig, "locate", "1").await;
    sent(&rig, "!ALL P").await;
    settled(
        &rig,
        &[
            ("error", error),
            ("hBusy", h_busy),
            ("vBusy", 0.0),
            ("lRB", l_rb),
            ("rRB", r_rb),
            ("h_Busy", 0.0),
            ("v_Busy", 0.0),
        ],
    )
    .await;
    said(&rig, msg).await;
}

#[epics_base_rs::epics_test]
async fn an_error_reply_shows_the_controller_message() {
    if rig::rerun() {
        return;
    }
    locate_reply("%H-1 ERROR; 6", 6.0, "Value Out of Range", 0.0, 1.0, 2.0).await;
}

/// `sscanf(word3, "%d")` stops at the `;`.
#[epics_base_rs::epics_test]
async fn an_error_code_followed_by_a_semicolon_scans() {
    if rig::rerun() {
        return;
    }
    locate_reply("%H-1 ERROR; 6;", 6.0, "Value Out of Range", 0.0, 1.0, 2.0).await;
}

#[epics_base_rs::epics_test]
async fn an_error_reply_without_a_code_is_unknown() {
    if rig::rerun() {
        return;
    }
    locate_reply("%V-1 ERROR;", 16.0, "V-1: unknown error", 0.0, 1.0, 2.0).await;
}

/// An id past 24 characters is cut so the message still fits `errMsg`.
///
/// C defect fixed: C's `sprintf` ran this message past the 40-byte
/// `errMsg` for an id of 25 characters or more.
#[epics_base_rs::epics_test]
async fn an_unknown_error_from_a_long_id_fits_the_message() {
    if rig::rerun() {
        return;
    }
    locate_reply(
        "%ABCDEFGHIJKLMNOPQRSTUVWXYZ0123 ERROR;",
        16.0,
        "ABCDEFGHIJKLMNOPQRSTUVWX: unknown error",
        0.0,
        1.0,
        2.0,
    )
    .await;
}

/// The failed scan leaves error at its last value, 0, and the message is
/// `hscErrors[0]`.
#[epics_base_rs::epics_test]
async fn an_error_code_that_does_not_scan_keeps_the_last_error() {
    if rig::rerun() {
        return;
    }
    locate_reply("%H-1 ERROR; x", 0.0, "Missing Command", 0.0, 1.0, 2.0).await;
}

#[epics_base_rs::epics_test]
async fn the_last_error_code_shows_its_message() {
    if rig::rerun() {
        return;
    }
    locate_reply(
        "%H-1 ERROR; 13",
        13.0,
        "Invalid Motor Specified",
        0.0,
        1.0,
        2.0,
    )
    .await;
}

/// C defect fixed: C indexed the 14-entry `hscErrors` with any code.
#[epics_base_rs::epics_test]
async fn an_error_code_past_the_table_is_unknown() {
    if rig::rerun() {
        return;
    }
    locate_reply("%H-1 ERROR; 14", 14.0, "H-1: unknown error", 0.0, 1.0, 2.0).await;
}

/// The id is cut to 24 characters on this path as on the codeless one.
#[epics_base_rs::epics_test]
async fn a_long_id_with_a_code_past_the_table_fits_the_message() {
    if rig::rerun() {
        return;
    }
    locate_reply(
        "%ABCDEFGHIJKLMNOPQRSTUVWXY ERROR; 14",
        14.0,
        "ABCDEFGHIJKLMNOPQRSTUVWX: unknown error",
        0.0,
        1.0,
        2.0,
    )
    .await;
}

/// C defect fixed: C indexed `hscErrors` with a negative code.
#[epics_base_rs::epics_test]
async fn a_negative_error_code_is_unknown() {
    if rig::rerun() {
        return;
    }
    locate_reply("%H-1 ERROR; -1", -1.0, "H-1: unknown error", 0.0, 1.0, 2.0).await;
}

/// The refusal leaves error at 15, which the unscanned code keeps.
///
/// C defect fixed: C indexed `hscErrors` with that stale 15.
#[epics_base_rs::epics_test]
async fn an_error_code_that_does_not_scan_after_a_refusal_is_unknown() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|hsc| hsc.set("H-1", |m| m.outer = 4000)).await;
    rig.hsc.reply_to("!ALL P", "%H-1 ERROR; x");
    put_hsc(&rig, "locate", "1").await;
    // Behind this no position of the start is left to clear the refusal.
    said(&rig, "Missing Command").await;
    put_hsc(&rig, "l", "9").await;
    settled(&rig, &[("error", 15.0)]).await;
    put_hsc(&rig, "locate", "1").await;
    said(&rig, "H-1: unknown error").await;
    assert_eq!(v(&rig, "error"), 15.0);
}

#[epics_base_rs::epics_test]
async fn a_busy_reply_sets_the_axis_busy() {
    if rig::rerun() {
        return;
    }
    locate_reply("%H-1 BUSY;", 0.0, "no error", 1.0, 1.0, 2.0).await;
}

/// Five words with `OK` second are a position report.
#[epics_base_rs::epics_test]
async fn an_ok_reply_with_two_numbers_is_a_position() {
    if rig::rerun() {
        return;
    }
    locate_reply("%H-1 OK 2000 2400 x", 0.0, "no error", 0.0, 3.0, 4.0).await;
}

#[epics_base_rs::epics_test]
async fn a_position_number_scans_up_to_its_first_letter() {
    if rig::rerun() {
        return;
    }
    locate_reply("%H-1 OK 2000abc 2400 x", 0.0, "no error", 0.0, 3.0, 4.0).await;
}

#[epics_base_rs::epics_test]
async fn a_done_position_scans_up_to_its_semicolon() {
    if rig::rerun() {
        return;
    }
    locate_reply("%H-1 1600; 2000 DONE;", 0.0, "no error", 0.0, 2.0, 3.0).await;
}

/// `pos_a` keeps 400, V-1's last `DONE`, so lRB is (400 - 800) / 400.
#[epics_base_rs::epics_test]
async fn a_done_whose_first_number_does_not_scan_keeps_the_stale_one() {
    if rig::rerun() {
        return;
    }
    locate_reply("%H-1 x 2000 DONE;", 0.0, "no error", 0.0, -1.0, 3.0).await;
}

#[epics_base_rs::epics_test]
async fn a_reply_it_does_not_understand_changes_nothing() {
    if rig::rerun() {
        return;
    }
    locate_reply("%H-1 WHAT", 0.0, "no error", 0.0, 1.0, 2.0).await;
}

/// `%s` splits on C white space only, so the reply is one word.
#[epics_base_rs::epics_test]
async fn a_no_break_space_does_not_split_words() {
    if rig::rerun() {
        return;
    }
    locate_reply("%H-1\u{a0}BUSY;", 0.0, "no error", 0.0, 1.0, 2.0).await;
}

/// The last locate's read ends in a timeout, so SEVR is still set when
/// the move starts and the dry read before it does not run. The queued
/// `DONE` for H-1 is then processed: lRB (1000 - 800) / 400 and rRB
/// (1700 - 800) / 400. The move itself polls busy.
#[epics_base_rs::epics_test]
async fn a_queued_done_for_the_moving_axis_is_processed() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    rig.hsc.set("H-1", |m| m.busy_polls = 1000);
    rig.hsc.send(" %H-1 1000 1700 DONE;");
    put_hsc(&rig, "l", "1.5").await;
    sent(&rig, "!H-1 M ").await;
    settled(
        &rig,
        &[
            ("lRB", 0.5),
            ("rRB", 2.25),
            ("hBusy", 1.0),
            ("h_Busy", 1.0),
            ("l", 1.5),
        ],
    )
    .await;
    assert!(eventually(|| after_boot(&rig).len() >= 2).await);
    assert_eq!(after_boot(&rig)[..2], ["!H-1 M 1400 1600", "!ALL P"]);
}

#[epics_base_rs::epics_test]
async fn stop_kills_every_axis() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    put_hsc(&rig, "stop", "1").await;
    sent(&rig, "!ALL K").await;
    settled(&rig, &[("stop", 0.0)]).await;
}

/// `0 I` sets both motors of every module to their origin.
#[epics_base_rs::epics_test]
async fn calibrate_zeroes_every_axis() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    put_hsc(&rig, "calib", "1").await;
    sent(&rig, "!ALL 0 I").await;
    settled(
        &rig,
        &[("calib", 0.0), ("lRB", 0.0), ("rRB", 0.0), ("l", 0.0)],
    )
    .await;
    assert_eq!(after_boot(&rig)[..2], ["!ALL 0 I", "!ALL P"]);
}

/// `"%*s %*s %d"` reads `600;` as 600, so the low limit is (0 - 600) / 400.
/// A target of -1.1 is clamped by the record's DRVL of -1 before the
/// program sees it.
#[epics_base_rs::epics_test]
async fn an_origin_reply_scans_up_to_its_semicolon() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|hsc| hsc.reply_to("!H-1 R 2", "%H-1 OK 600;")).await;
    for (pv, c) in [
        ("hOriginLI", 600.0),
        ("hOuterLimitLI", 4800.0),
        ("l.LOPR", -1.5),
        ("l.HOPR", 10.5),
        ("error", 0.0),
        ("lRB", 1.5),
    ] {
        assert_eq!(v(&rig, pv), c, "{pv}");
    }
    put_hsc(&rig, "l", "-1.1").await;
    settled(&rig, &[("l", -1.0), ("lRB", -1.0)]).await;
    moved(&rig, "!H-1 M 200 1600").await;
    assert_eq!(v(&rig, "error"), 0.0);
    assert_eq!(s(&rig, "errMsg"), "no error");
}

/// An axis whose origin does not scan keeps the template's limits, not the
/// 20 an 8400 outer limit would give. It shows no position and does not
/// move, and leaves the other axis its moves. A later locate reads the origin
/// again.
#[epics_base_rs::epics_test]
async fn an_axis_without_its_origin_waits_for_it() {
    if rig::rerun() {
        return;
    }
    let setup = |hsc: &Hsc1| {
        h1(hsc);
        hsc.set("H-1", |m| m.outer = 8400);
        hsc.reply_to("!H-1 R 2", "%H-1 OK");
    };
    let rig = rig::start(&xia_slit, "xia_slit.db", HV, setup, IDS).await;
    // H-1 is asked two questions.
    init_sent(&rig, BOOT_SEEN.len() - 7).await;
    said(&rig, "origin or limits not read").await;
    for (pv, c) in [
        ("hOriginLI", 0.0),
        ("hOuterLimitLI", 0.0),
        ("l.LOPR", -1.0),
        ("l.HOPR", 10.0),
        ("r.HOPR", 10.0),
        ("r.DRVH", 10.0),
        ("width.HOPR", 20.0),
        ("error", 18.0),
        ("lRB", 0.0),
        ("rRB", 0.0),
    ] {
        assert_eq!(v(&rig, pv), c, "{pv}");
    }
    put_hsc(&rig, "l", "3").await;
    said(&rig, "H origin or limits not read").await;
    settled(&rig, &[("l", 0.0), ("h_Busy", 0.0)]).await;
    put_hsc(&rig, "t", "1").await;
    v_at(&rig, 0.0, 1.0).await;
    rig.hsc.reply_to("!H-1 R 2", "%H-1 OK 800");
    read_again(&rig).await;
    h_at(&rig, 1.0, 2.0).await;
    settled(
        &rig,
        &[
            ("hOuterLimitLI", 8400.0),
            ("l.LOPR", -2.0),
            ("l.HOPR", 19.0),
        ],
    )
    .await;
    put_hsc(&rig, "l", "3").await;
    h_at(&rig, 3.0, 2.0).await;
    let moves = ["!V-1 M 800 400", "!H-1 M 2000 1600"];
    assert_eq!(orders(&rig, 1), moves);
}

/// `n` modules, H-1 first and V-1 at `v_at`, so each `!ALL P` gets `n` replies.
/// Both axes move on the controller after init, and a locate is read.
async fn fifo(n: usize, v_at: usize) -> Rig {
    let mut ids: Vec<String> = (0..n).map(|k| format!("X{k:02}")).collect();
    ids[0] = "H-1".into();
    ids[v_at] = "V-1".into();
    let ids: Vec<&str> = ids.iter().map(String::as_str).collect();
    let setup = |hsc: &Hsc1| {
        h1(hsc);
        hsc.set("V-1", |m| (m.a, m.b) = (1200, 1600));
    };
    let rig = rig::start(&xia_slit, "xia_slit.db", &ids, setup, IDS).await;
    booted(&rig).await;
    loaded(&rig, "height").await;
    rig.hsc.set("H-1", |m| (m.a, m.b) = (2000, 2400));
    rig.hsc.set("V-1", |m| (m.a, m.b) = (800, 1200));
    put_hsc(&rig, "locate", "1").await;
    rig
}

/// The oldest reply goes when the FIFO is full, but not the last one of an
/// axis: 199 fit, and of 200 and 201 H-1's is the oldest.
///
/// C defect fixed: 40 filled C's, which counted as empty then: both axes were
/// without a position.
#[epics_base_rs::epics_test]
async fn no_number_of_replies_loses_a_position() {
    let cases = [(40, 39), (199, 198), (200, 199), (201, 200), (201, 1)];
    let Some(&(n, v_at)) = rig::case_of(&cases) else {
        return;
    };
    let rig = fifo(n, v_at).await;
    settled(
        &rig,
        &[
            ("error", 0.0),
            ("lRB", 3.0),
            ("rRB", 4.0),
            ("tRB", 1.0),
            ("bRB", 2.0),
        ],
    )
    .await;
}

/// A client that asks for a locate at every pass keeps no answer back.
///
/// C defect fixed: C took them after the last locate.
#[epics_base_rs::epics_test]
async fn a_position_is_taken_between_two_locates() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|hsc| hsc.set("H-1", |m| m.busy_polls = 3)).await;
    put_hsc(&rig, "l", "1.5").await;
    let locates = || after_boot(&rig).iter().filter(|c| *c == "!ALL P").count();
    while v(&rig, "lRB") != 1.5 {
        assert!(locates() < 15, "lRB {}", v(&rig, "lRB"));
        if v(&rig, "locate") == 0.0 {
            put_hsc(&rig, "locate", "1").await;
        }
        rig::exit_if_reply_missed();
        // not-a-wait: between two looks
        task::sleep(Duration::from_millis(1)).await;
    }
    h_at(&rig, 1.5, 2.0).await;
}

/// Put `locate` and wait until its `!ALL P` is sent.
async fn locate(rig: &Rig) {
    let n = rig.hsc.seen().len();
    put_hsc(rig, "locate", "1").await;
    assert!(
        eventually(|| rig.hsc.seen().len() > n).await,
        "no locate after {:?}",
        rig.hsc.seen()
    );
}

/// A silent controller fails a locate's read with no reply. Two such
/// locates in a row leave error 0; the third shows error 18.
///
/// C defect fixed: nothing enters C's `comm_error`, so a silent
/// controller kept "no error".
#[epics_base_rs::epics_test]
async fn a_third_locate_without_a_reply_is_a_comm_error() {
    if rig::rerun() {
        return;
    }
    let mut rig = boot(|_| {}).await;
    rig.silence();
    locate(&rig).await;
    locate(&rig).await;
    quiet().await;
    assert_eq!(v(&rig, "error"), 0.0);
    assert_eq!(s(&rig, "errMsg"), "no error");
    locate(&rig).await;
    let state = || (v(&rig, "error"), s(&rig, "errMsg"));
    assert!(
        eventually(|| state() == (18.0, "communications error".into())).await,
        "error, errMsg {:?}",
        state()
    );
}

/// A move to a silent controller polls without a reply until the error,
/// which releases hBusy and the h_Busy busy record.
///
/// C defect fixed: C kept both busy and polled every 0.2 s.
#[epics_base_rs::epics_test]
async fn a_comm_error_releases_a_moving_axis() {
    if rig::rerun() {
        return;
    }
    let mut rig = boot(|_| {}).await;
    rig.silence();
    // A client that waits for the end of the move looks at error then.
    let ends = [("error", 18.0), ("hBusy", 0.0), ("h_Busy", 0.0)];
    let order = async || put_hsc(&rig, "l", "1.5").await;
    rig::shown_in_turn(&rig, order, &ends).await;
    let state = || {
        (
            ["error", "hBusy", "h_Busy"].map(|pv| v(&rig, pv)),
            s(&rig, "errMsg"),
        )
    };
    assert!(
        eventually(|| state() == ([18.0, 0.0, 0.0], "communications error".into())).await,
        "error, hBusy, h_Busy, errMsg {:?}",
        state()
    );
    assert_eq!((v(&rig, "lRB"), v(&rig, "vBusy")), (1.0, 0.0));
}

/// The first read of each axis times out, so init asks it nothing more and
/// ends in error 18 after one locate. The limits keep the template's values.
///
/// C defect fixed: C counted the timeouts but kept "no error".
#[epics_base_rs::epics_test]
async fn a_controller_silent_from_boot_is_a_comm_error() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let rig = rig::start(
        &xia_slit,
        "xia_slit.db",
        HV,
        |hsc| {
            h1(hsc);
            hsc.set_silent(true);
        },
        IDS,
    )
    .await;
    let all = ["!ALL K", "!ALL P", "!H-1 R 1", "!V-1 R 1", "!ALL P"];
    init_sent(&rig, all.len()).await;
    assert_eq!(rig.hsc.seen()[..all.len()], all);
    settled(
        &rig,
        &[
            ("error", 18.0),
            ("hBusy", 0.0),
            ("l.LOPR", -1.0),
            ("l.HOPR", 10.0),
        ],
    )
    .await;
    said(&rig, "communications error").await;
    assert!(rig.hsc.seen()[all.len()..].iter().all(|c| c == "!ALL P"));
}

/// Without the outer limit and the origin of an axis neither they nor the
/// limits of its targets change, and it shows no position.
fn not_read(rig: &Rig, axis: &str) {
    let blade = if axis == "h" { "l" } else { "b" };
    for (pv, c) in [
        (format!("{axis}OuterLimitLI"), 0.0),
        (format!("{axis}OriginLI"), 0.0),
        (format!("{blade}.LOPR"), -1.0),
        (format!("{blade}.HOPR"), 10.0),
        (format!("{blade}RB"), 0.0),
    ] {
        assert_eq!(v(rig, &pv), c, "{pv}");
    }
}

/// Ask for a locate until the axes that were not read are.
async fn read_again(rig: &Rig) {
    locate_until(rig, || v(rig, "error") == 0.0).await;
}

/// Ask for a locate until `read`: an axis is not asked again before its late
/// answer must have come.
///
/// The program takes the next locate before the replies to the last one, so
/// puts that come as fast as it reads keep it from them.
async fn locate_until(rig: &Rig, read: impl Fn() -> bool) {
    let start = Instant::now();
    while !read() {
        assert!(start.elapsed() < FACT_BUDGET, "{:?}", s(rig, "errMsg"));
        put_hsc(rig, "locate", "1").await;
        ms(1000).await;
        rig::exit_if_reply_missed();
    }
}

/// An answer that comes after its read timed out is not taken for the answer to
/// the next question. Each later read of the axis would get the answer before
/// its own: the outer limit for the origin, which puts the blades and their
/// limits off by millimetres with error 0.
///
/// C defect fixed: C took it.
#[epics_base_rs::epics_test]
async fn a_late_answer_is_none_to_the_next_question() {
    // The replies after a late one are late too. An axis works without R 5.
    let Some(&(question, late, lost)) = rig::case_of(&[
        ("!H-1 R 5", 700, None),
        ("!H-1 R 1", 320, Some("h")),
        ("!H-1 R 1", 700, Some("h")),
        ("!H-1 R 2", 700, Some("h")),
        ("!V-1 R 5", 320, None),
        ("!V-1 R 1", 1500, Some("v")),
    ]) else {
        return;
    };
    let setup = |hsc: &Hsc1| {
        h1(hsc);
        hsc.set("H-1", |m| m.step_delay = 3);
        hsc.set("V-1", |m| (m.a, m.b, m.step_delay) = (800, 1200, 4));
        hsc.reply_late_to(question, late);
    };
    let mut rig = rig::start(&xia_slit, "xia_slit.db", HV, setup, IDS).await;
    rig.expect_missed_reply();
    let missed = || {
        rig::run_again_if(rig.hsc.late_reply_was_in_time());
        v(&rig, "error") == 18.0
    };
    if let Some(axis) = lost {
        assert!(eventually(missed).await, "no error");
        not_read(&rig, axis);
    } else {
        assert!(eventually(|| missed() || v(&rig, "bRB") != 0.0).await);
    }
    // One that does without R 5 shows no error.
    let delays = || [v(&rig, "hStepDelayLI"), v(&rig, "vStepDelayLI")];
    locate_until(&rig, || v(&rig, "error") == 0.0 && delays() == [3.0, 4.0]).await;
    h_at(&rig, 1.0, 2.0).await;
    v_at(&rig, 2.0, 1.0).await;
    settled(
        &rig,
        &[
            ("hStepDelayLI", 3.0),
            ("vStepDelayLI", 4.0),
            ("hOuterLimitLI", 4800.0),
            ("hOriginLI", 800.0),
            ("l.LOPR", -2.0),
            ("l.HOPR", 10.0),
            ("vOuterLimitLI", 4400.0),
            ("vOriginLI", 400.0),
            ("b.LOPR", -1.0),
            ("b.HOPR", 10.0),
            ("error", 0.0),
        ],
    )
    .await;
    let n = rig.hsc.seen().len();
    put_hsc(&rig, "l", "3").await;
    h_at(&rig, 3.0, 2.0).await;
    put_hsc(&rig, "b", "3").await;
    v_at(&rig, 3.0, 1.0).await;
    assert_eq!(orders(&rig, n), ["!H-1 M 2000 1600", "!V-1 M 800 1600"]);
}

/// An answer to `R 1` that comes twice, or later than the reads in front of the
/// limits wait, is no origin.
#[epics_base_rs::epics_test]
async fn an_outer_limit_is_not_the_origin() {
    let Some(&late) = rig::case_of(&[true, false]) else {
        return;
    };
    let setup = |hsc: &Hsc1| {
        h1(hsc);
        if late {
            hsc.stall("!H-1 R", "!H-1 R 1", "!H-1 R 1");
            hsc.replies_late_to("!H-1 R 1", &[0, 1, 0]);
        } else {
            hsc.reply_to("!H-1 R 2", "%H-1 OK 4800\r\n%H-1 OK 800");
        }
    };
    let mut rig = rig::start(&xia_slit, "xia_slit.db", HV, setup, IDS).await;
    if late {
        rig.expect_missed_reply();
        settled(&rig, &[("error", 18.0)]).await;
        put_hsc(&rig, "init", "1").await;
        assert!(eventually(|| rig.hsc.seen_at("!H-1 R 2").len() == 1).await);
    } else {
        said(&rig, "H origin 4800 >= outer limit 4800").await;
        rig.hsc.reply_to("!H-1 R 2", "%H-1 OK 800");
    }
    read_again(&rig).await;
    h_at(&rig, 1.0, 2.0).await;
    let limits = [("l.LOPR", -2.0), ("l.HOPR", 10.0), ("hOriginLI", 800.0)];
    settled(&rig, &limits).await;
}

/// An outer limit that is another when it is asked for again is none.
#[epics_base_rs::epics_test]
async fn an_outer_limit_comes_twice_alike() {
    if rig::rerun() {
        return;
    }
    let setup = |hsc: &Hsc1| {
        h1(hsc);
        hsc.replies_to("!H-1 R 1", &["%H-1 OK 9000", "%H-1 OK 4800"]);
    };
    let rig = rig::start(&xia_slit, "xia_slit.db", HV, setup, IDS).await;
    said(&rig, "origin or limits not read").await;
    settled(&rig, &[("error", 18.0), ("l.LOPR", -1.0)]).await;
    read_again(&rig).await;
    h_at(&rig, 1.0, 2.0).await;
    settled(&rig, &[("l.HOPR", 10.0), ("hOuterLimitLI", 4800.0)]).await;
}

/// A controller set up with an origin that is not below its outer limit has a
/// slit that cannot open. The numbers are shown while they are what comes, so
/// that a user can tell it from a bad line.
#[epics_base_rs::epics_test]
async fn an_origin_not_below_the_outer_limit_is_refused() {
    let Some(&(axis, wrong, shown)) = rig::case_of(&[
        ("H", 5000, "5000 >= outer limit 4800"),
        ("V", 4400, "4400 >= outer limit 4400"),
    ]) else {
        return;
    };
    let (blade, origin, low, mv) = match axis {
        "H" => ("l", 800, -2.0, "!H-1 M 2000 1600"),
        _ => ("b", 400, -1.0, "!V-1 M 400 1600"),
    };
    let question = format!("!{axis}-1 R 2");
    let setup = |hsc: &Hsc1| {
        h1(hsc);
        hsc.reply_to(&question, &format!("%{axis}-1 OK {wrong}"));
    };
    let rig = rig::start(&xia_slit, "xia_slit.db", HV, setup, IDS).await;
    let shown = format!("{axis} origin {shown}");
    said(&rig, &shown).await;
    let limit = format!("{blade}.LOPR");
    settled(&rig, &[("error", 18.0), (&limit, -1.0)]).await;
    let n = rig.hsc.seen().len();
    let refused = format!("{axis} origin or limits not read");
    said_upon(&rig, async || put_hsc(&rig, blade, "3").await, &refused).await;
    settled(&rig, &[(blade, 0.0)]).await;
    locate_until(&rig, || s(&rig, "errMsg") == shown).await;
    rig.hsc.reply_to(&question, &format!("%{axis}-1 OK"));
    locate_until(&rig, || s(&rig, "errMsg") == "origin or limits not read").await;
    rig.hsc
        .reply_to(&question, &format!("%{axis}-1 OK {origin}"));
    read_again(&rig).await;
    said(&rig, "no error").await;
    settled(&rig, &[(&limit, low)]).await;
    assert_eq!(orders(&rig, n), [""; 0]);
    put_hsc(&rig, blade, "3").await;
    sent(&rig, mv).await;
}

/// The answer names the axis that was asked and is of the kind that was asked
/// for; another text before it is read away. If it does not come the axis is
/// not read, and nothing more is asked of it: the answer could still come.
///
/// C defect fixed: C took any text.
#[epics_base_rs::epics_test]
async fn a_limit_or_an_origin_is_taken_from_its_own_answer_only() {
    const OUTER: &str = "!H-1 R 1";
    const ORIGIN: &str = "!H-1 R 2";
    let Some(&(question, reply, read)) = rig::case_of(&[
        (OUTER, "%H-1 400 400 DONE;\r\n%H-1 OK 4800", true),
        (OUTER, "%H-1 OK 400 400 DONE;\r\n%H-1 OK 4800", true),
        (ORIGIN, "%V-1 ERROR; 1\r\n%H-1 OK 800", true),
        (ORIGIN, "%V-1 OK 400\r\n%H-1 OK 800", true),
        (OUTER, "", false),
        (ORIGIN, "", false),
        (ORIGIN, "%H-1 400 400 DONE;", false),
        (ORIGIN, "%V-1 ERROR; 1", false),
        (ORIGIN, "%V-1 OK 400", false),
        (ORIGIN, "%H-1 ERROR; 1", false),
    ]) else {
        return;
    };
    let setup = |hsc: &Hsc1| {
        h1(hsc);
        hsc.reply_to(question, reply);
    };
    let mut rig = rig::start(&xia_slit, "xia_slit.db", HV, setup, IDS).await;
    if !read {
        rig.expect_missed_reply();
        settled(&rig, &[("error", 18.0)]).await;
        not_read(&rig, "h");
        let of_h =
            |seen: Vec<String>| Vec::from_iter(seen.into_iter().filter(|c| c.contains("H-1")));
        let to = BOOT_SEEN.iter().position(|c| *c == question).unwrap();
        let asked = of_h(BOOT_SEEN[..=to].iter().map(|c| c.to_string()).collect());
        let seen = of_h(rig.hsc.seen());
        rig::run_again_if(seen.len() < asked.len() || v(&rig, "vOuterLimitLI") == 0.0);
        assert_eq!(seen, asked);
        put_hsc(&rig, "l", "3").await;
        said(&rig, "H origin or limits not read").await;
        settled(&rig, &[("l", 0.0), ("h_Busy", 0.0)]).await;
        put_hsc(&rig, "t", "1").await;
        v_at(&rig, 0.0, 1.0).await;
        rig.hsc.reply_to(
            question,
            if question == OUTER {
                "%H-1 OK 4800"
            } else {
                "%H-1 OK 800"
            },
        );
        read_again(&rig).await;
    }
    h_at(&rig, 1.0, 2.0).await;
    settled(
        &rig,
        &[
            ("hOuterLimitLI", 4800.0),
            ("hOriginLI", 800.0),
            ("l.LOPR", -2.0),
            ("l.HOPR", 10.0),
            ("error", 0.0),
        ],
    )
    .await;
}

/// A controller that refuses a parameter of the program's displays leaves the
/// axis its limits, its moves and the other parameters.
#[epics_base_rs::epics_test]
async fn a_refused_parameter_leaves_the_axis_its_moves() {
    let Some(&refused) = rig::case_of(&["R 5", "R 6", "R 7"]) else {
        return;
    };
    let set = |m: &mut Module| (m.csw, m.step_delay, m.backlash) = (2, 3, 25);
    let rig = boot(|hsc| {
        for id in HV {
            hsc.set(id, set);
            hsc.reply_to(&format!("!{id} {refused}"), &format!("%{id} ERROR; 5"));
        }
    })
    .await;
    assert_eq!(rig.hsc.seen(), BOOT_SEEN);
    h_at(&rig, 1.0, 2.0).await;
    for axis in ["h", "v"] {
        for (cmd, li, value) in [
            ("R 5", "StepDelayLI", 3.0),
            ("R 6", "GearBacklashLI", 25.0),
            ("R 7", "StatPwrMI", 2.0),
        ] {
            let want = if cmd == refused { 0.0 } else { value };
            assert_eq!(v(&rig, &format!("{axis}{li}")), want, "{axis} {cmd}");
        }
    }
    put_hsc(&rig, "l", "3").await;
    h_at(&rig, 3.0, 2.0).await;
    put_hsc(&rig, "b", "3").await;
    v_at(&rig, 3.0, 0.0).await;
    let moves = ["!H-1 M 2000 1600", "!V-1 M 400 1600"];
    assert_eq!(orders(&rig, BOOT_SEEN.len()), moves);
    assert_eq!(v(&rig, "error"), 0.0);
}

#[epics_base_rs::epics_test]
async fn a_new_module_does_not_show_the_parameters_of_the_one_before() {
    let Some(&reply) = rig::case_of(&["%H-2 ERROR; 5", ""]) else {
        return;
    };
    let setup = |hsc: &Hsc1| {
        h1(hsc);
        hsc.set("H-1", |m| {
            (m.csw, m.step_delay, m.backlash) = (2, 3, 25);
        });
        hsc.set("H-2", |m| {
            (m.outer, m.origin, m.a, m.b) = (4800, 800, 1600, 2000);
        });
        for question in ["R 5", "R 6", "R 7"] {
            hsc.reply_to(&format!("!H-2 {question}"), reply);
        }
    };
    let ids = ["H-1", "H-2", "V-1"];
    let mut rig = rig::start(&xia_slit, "xia_slit.db", &ids, setup, IDS).await;
    h_at(&rig, 1.0, 2.0).await;
    let shown = |step_delay, backlash, power| {
        [
            ("hStepDelayLI", step_delay),
            ("hGearBacklashLI", backlash),
            ("hStatPwrMI", power),
        ]
    };
    settled(&rig, &shown(3.0, 25.0, 2.0)).await;
    if reply.is_empty() {
        rig.expect_missed_reply();
    }
    put_hsc(&rig, "hID", "H-2").await;
    h_at(&rig, 2.0, 3.0).await;
    settled(&rig, &shown(0.0, 0.0, 0.0)).await;
    assert_eq!(v(&rig, "error"), 0.0);
}

/// An answer that comes twice is taken for the answer to the next question, and
/// so are all after it on a line that is slow enough. The numbers are shown when
/// they came twice alike, and until then none is. Equal numbers among them must
/// not make two wrong rounds agree.
#[epics_base_rs::epics_test]
async fn a_parameter_that_is_answered_twice_is_none_of_the_next() {
    const ASKED: [&str; 6] = ["R 5", "R 6", "R 7", "R 7", "R 6", "R 5"];
    // Step delay, backlash and status word; for H-1 and V-1 the first of ASKED
    // that gets the answer before its own; whether all after it do too.
    let Some(&([delay, backlash, csw], first, all_after)) = rig::case_of(&[
        ([3, 25, 2], [0, 1], true),
        ([3, 25, 2], [2, 3], true),
        ([3, 25, 2], [4, 5], true),
        ([3, 25, 2], [6, 0], true),
        ([3, 25, 3], [0, 1], true),
        ([3, 25, 3], [2, 3], true),
        ([3, 25, 3], [4, 5], true),
        ([3, 25, 3], [6, 0], true),
        ([3, 3, 2], [0, 1], true),
        ([3, 3, 2], [2, 3], true),
        ([3, 3, 2], [4, 5], true),
        ([3, 3, 2], [6, 0], true),
        ([3, 3, 3], [0, 1], true),
        ([3, 3, 3], [2, 3], true),
        ([3, 3, 3], [4, 5], true),
        ([3, 3, 3], [6, 0], true),
        ([3, 25, 3], [0, 1], false),
        ([3, 25, 3], [2, 3], false),
        ([3, 25, 3], [4, 5], false),
    ]) else {
        return;
    };
    let own = [4800, delay, backlash, csw, csw, backlash, delay];
    let told = |first: usize, n: usize| {
        let before = n == first || (n > first && all_after);
        own[if before { n } else { n + 1 }]
    };
    // It asks until two answers to a question differ.
    let differs = |first| (3..6).find(|&n| told(first, n) != told(first, 5 - n));
    let setup = |hsc: &Hsc1| {
        h1(hsc);
        for (id, first) in HV.iter().zip(first) {
            hsc.set(id, |m| {
                (m.outer, m.csw, m.step_delay, m.backlash) = (4800, csw, delay, backlash)
            });
            let last = differs(first).unwrap_or(5);
            for (n, question) in ASKED[..3].iter().enumerate() {
                let mut replies = vec![told(first, n), told(first, 5 - n), own[n + 1]];
                if 5 - n > last {
                    replies.remove(1);
                }
                let replies: Vec<_> = replies.iter().map(|v| format!("%{id} OK {v}")).collect();
                let replies: Vec<_> = replies.iter().map(|r| &**r).collect();
                hsc.replies_to(&format!("!{id} {question}"), &replies);
            }
        }
        if first[0] == 6 {
            let twice = "%H-1 OK 3\r\n%V-1 OK 4800";
            hsc.replies_to("!V-1 R 1", &[twice, "%V-1 OK 4800"]);
        }
    };
    let rig = rig::start(&xia_slit, "xia_slit.db", HV, setup, IDS).await;
    let shown = || {
        ["h", "v"].map(|axis| {
            ["StepDelayLI", "GearBacklashLI", "StatPwrMI"]
                .map(|li| v(&rig, &format!("{axis}{li}")) as i32)
        })
    };
    let right = [delay, backlash, csw];
    h_at(&rig, 1.0, 2.0).await;
    let at_first = shown();
    rig::run_again_if(
        HV.iter()
            .any(|id| rig.hsc.seen_at(&format!("!{id} R 5")).len() > 2),
    );
    let shown_at_first = |f| if differs(f).is_none() { right } else { [0; 3] };
    assert_eq!(at_first, first.map(shown_at_first));
    for (id, first) in HV.iter().zip(first) {
        let asked = rig.hsc.seen().into_iter();
        let asked = asked.filter_map(|c| Some(c.strip_prefix(&format!("!{id} "))?.to_string()));
        let asked: Vec<_> = asked.filter(|c| ASKED.contains(&&**c)).collect();
        assert_eq!(asked, ASKED[..=differs(first).unwrap_or(5)]);
    }
    let from = rig.hsc.seen().len();
    put_hsc(&rig, "l", "3").await;
    h_at(&rig, 3.0, 2.0).await;
    assert_eq!(orders(&rig, from), ["!H-1 M 2000 1600"]);
    locate_until(&rig, || shown() == [right; 2]).await;
    settled(&rig, &[("error", 0.0), ("hOuterLimitLI", 4800.0)]).await;
}

/// A parameter that is not answered at the start leaves the axis its moves
/// too, and is asked for again.
#[epics_base_rs::epics_test]
async fn a_parameter_without_an_answer_is_asked_for_again() {
    if rig::rerun() {
        return;
    }
    let setup = |hsc: &Hsc1| {
        h1(hsc);
        hsc.set("H-1", |m| m.step_delay = 3);
        hsc.reply_to("!H-1 R 5", "");
    };
    let rig = rig::start(&xia_slit, "xia_slit.db", HV, setup, IDS).await;
    h_at(&rig, 1.0, 2.0).await;
    let from = rig.hsc.seen().len();
    put_hsc(&rig, "l", "3").await;
    h_at(&rig, 3.0, 2.0).await;
    assert_eq!(orders(&rig, from), ["!H-1 M 2000 1600"]);
    assert_eq!((v(&rig, "error"), v(&rig, "hStepDelayLI")), (0.0, 0.0));
    rig.hsc.reply_to("!H-1 R 5", "%H-1 OK 3");
    locate_until(&rig, || v(&rig, "hStepDelayLI") == 3.0).await;
    h_at(&rig, 3.0, 2.0).await;
    assert_eq!(v(&rig, "error"), 0.0);
}

/// Answers that a stalled line kept back come in front of the answer to the
/// next question. All of them are read away before the limits are taken.
#[epics_base_rs::epics_test]
async fn the_answers_of_a_long_stall_are_none_to_the_next_questions() {
    let Some(&(from, to)) = rig::case_of(&[
        ("!H-1 R", "!H-1 R"),
        ("!H-1 R 2", "!H-1 R"),
        ("!V-1 R", "!V-1 R"),
        ("!V-1 R 2", "!V-1 R"),
    ]) else {
        return;
    };
    let setup = |hsc: &Hsc1| {
        h1(hsc);
        hsc.set("V-1", |m| {
            (m.outer, m.origin, m.a, m.b) = (4200, 600, 1000, 1400);
        });
        hsc.stall("!", from, to);
    };
    let mut rig = rig::start(&xia_slit, "xia_slit.db", HV, setup, IDS).await;
    rig.expect_missed_reply();
    assert!(eventually(|| v(&rig, "error") == 18.0).await);
    // not-a-wait: the time after which a question is asked again
    ms(5500).await;
    read_again(&rig).await;
    rig::run_again_if(rig.hsc.end_of_stall_was_slow());
    h_at(&rig, 1.0, 2.0).await;
    v_at(&rig, 2.0, 1.0).await;
    settled(
        &rig,
        &[
            ("hOuterLimitLI", 4800.0),
            ("hOriginLI", 800.0),
            ("l.LOPR", -2.0),
            ("l.HOPR", 10.0),
            ("vOuterLimitLI", 4200.0),
            ("vOriginLI", 600.0),
            ("b.LOPR", -1.5),
            ("b.HOPR", 9.0),
            ("error", 0.0),
        ],
    )
    .await;
}

/// A late ERROR is no refusal of the question asked before the limits.
#[epics_base_rs::epics_test]
async fn a_late_error_leaves_an_axis_its_limits() {
    if rig::rerun() {
        return;
    }
    let setup = |hsc: &Hsc1| {
        h1(hsc);
        hsc.reply_to("!H-1 R 5", "%H-1 ERROR; 5");
        hsc.stall("!H-1", "!H-1 R 5", "!H-1 R");
    };
    let mut rig = rig::start(&xia_slit, "xia_slit.db", HV, setup, IDS).await;
    rig.expect_missed_reply();
    h_at(&rig, 1.0, 2.0).await;
    let from = rig.hsc.seen().len();
    put_hsc(&rig, "init", "1").await;
    let asked = |c: &str| {
        let seen = rig.hsc.seen();
        seen[from..].iter().filter(|seen| *seen == c).count()
    };
    assert!(eventually(|| asked("!H-1 R 2") > 0).await);
    // A missed answer leaves the limits to a later question too, but not each
    // time.
    let left = asked("!H-1 R 1") > 2;
    if left {
        epics_base_rs::stderr_println!("asked again: {:?}", rig.hsc.seen());
    }
    rig::run_again_if(left || rig.hsc.end_of_stall_was_slow());
    read_again(&rig).await;
    h_at(&rig, 1.0, 2.0).await;
    let limits = [("hOuterLimitLI", 4800.0), ("hOriginLI", 800.0)];
    settled(&rig, &limits).await;
}

/// Sets the wall clock, by which an axis is asked again after 5 s, to a pace at
/// which they outlast each wait of a test. The clock goes on by what is added.
fn slow_clock() -> Arc<Mutex<Duration>> {
    let (began, start) = (WallTime::now(), Instant::now());
    let added = Arc::new(Mutex::new(Duration::ZERO));
    let more = added.clone();
    let now = move || Some(began + start.elapsed() / 20 + *more.lock().unwrap());
    general_time::register_current_provider("slow", 1, now);
    added
}

/// A client that starts the program again does not have to ask for the next try
/// at an axis that was not read, but it comes when a late answer must be there.
/// One that gives an axis its right ID does not wait: an answer to the other ID
/// is none to this one.
#[epics_base_rs::epics_test]
async fn an_axis_that_was_not_read_is_asked_after_init() {
    let Some(&(pv, value)) = rig::case_of(&[("init", "1"), ("hID", "H-1")]) else {
        return;
    };
    let ids = [IDS[0], IDS[1]];
    let ids = if pv == "init" {
        ids
    } else {
        [("T:hsc1:hID", "H-7"), IDS[1]]
    };
    let setup = |hsc: &Hsc1| {
        h1(hsc);
        hsc.reply_to("!H-1 R 1", "");
        hsc.reply_to("!H-1 R 5", "");
    };
    if pv == "hID" {
        slow_clock();
    }
    let mut rig = rig::start(&xia_slit, "xia_slit.db", HV, setup, &ids).await;
    rig.expect_missed_reply();
    assert!(eventually(|| v(&rig, "error") == 18.0).await);
    assert!(eventually(|| rig.state() == Some("idle")).await);
    rig.hsc.reply_to("!H-1 R 1", "%H-1 OK 4800");
    rig.hsc.reply_to("!H-1 R 5", "%H-1 OK 0");
    put_hsc(&rig, pv, value).await;
    if pv == "init" {
        let asked = || rig.hsc.seen_at("!H-1 R 1");
        assert!(eventually(|| asked().len() > 1).await);
        let after = asked()[1] - asked()[0];
        assert!(after > Duration::from_millis(4900), "{after:?}");
        assert!(after < Duration::from_secs(20), "{after:?}");
    } else {
        assert!(eventually(|| !rig.hsc.seen_at("!H-1 R 1").is_empty()).await);
    }
    h_at(&rig, 1.0, 2.0).await;
    settled(&rig, &[("error", 0.0)]).await;
}

/// A move that is put while init waits with its questions goes out after them.
/// A stop goes out at once and voids it. V is not concerned.
#[epics_base_rs::epics_test]
async fn a_move_put_before_an_axis_is_asked_again_is_kept() {
    let Some(&stopped) = rig::case_of(&[false, true]) else {
        return;
    };
    let setup = |hsc: &Hsc1| {
        h1(hsc);
        hsc.reply_to("!H-1 R 1", "");
    };
    let clock = slow_clock();
    let mut rig = rig::start(&xia_slit, "xia_slit.db", HV, setup, IDS).await;
    rig.expect_missed_reply();
    assert!(eventually(|| v(&rig, "error") == 18.0).await);
    rig.hsc.reply_to("!H-1 R 1", "%H-1 OK 4800");
    put_hsc(&rig, "init", "1").await;
    // It pauses for 1.1 s before it starts.
    assert!(eventually(|| rig.state() == Some("init")).await);
    *clock.lock().unwrap() += Duration::from_millis(1200);
    assert!(eventually(|| rig.hsc.seen_at("!V-1 R 5").len() == 4).await);
    assert!(eventually(|| rig.state() == Some("idle")).await);
    put_hsc(&rig, "l", "2").await;
    put_hsc(&rig, "t", "1").await;
    sent(&rig, "!V-1 M 800 400").await;
    if stopped {
        put_hsc(&rig, "stop", "1").await;
        assert!(eventually(|| rig.hsc.seen_at("!ALL K").len() == 3).await);
        settled(&rig, &[("h_Busy", 0.0)]).await;
    } else {
        settled(&rig, &[("l", 2.0), ("h_Busy", 1.0), ("error", 18.0)]).await;
    }
    assert_eq!(rig.hsc.seen_at("!H-1 R 1").len(), 1);
    *clock.lock().unwrap() += Duration::from_secs(10);
    if stopped {
        h_at(&rig, 1.0, 2.0).await;
        settled(&rig, &[("l", 1.0), ("h_Busy", 0.0), ("error", 0.0)]).await;
        assert!(!rig.hsc.seen().iter().any(|c| c.starts_with("!H-1 M")));
    } else {
        sent(&rig, "!H-1 M 1600 1600").await;
        h_at(&rig, 2.0, 2.0).await;
        settled(&rig, &[("h_Busy", 0.0), ("error", 0.0)]).await;
    }
}

/// A stop meets an init, and a position is put right behind it. The kill for the
/// event of that stop, too, goes out before the move.
#[epics_base_rs::epics_test]
async fn a_move_put_behind_a_stop_during_init_is_not_killed() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    let from = rig.hsc.seen().len();
    rig::put_behind_a_stop(&rig, "init", from).await;
    h_at(&rig, 1.5, 2.0).await;
    quiet().await;
    rig::assert_killed_before_the_move(&orders(&rig, from));
}

/// One reply after the error clears it through the reply's `if (error)`.
#[epics_base_rs::epics_test]
async fn one_reply_clears_a_comm_error() {
    if rig::rerun() {
        return;
    }
    let mut rig = boot(|_| {}).await;
    rig.silence();
    for _ in 0..3 {
        locate(&rig).await;
    }
    assert!(eventually(|| v(&rig, "error") == 18.0).await);
    rig.hsc.reply_to("!ALL P", "%H-1 1600 2000 DONE;");
    rig.answer().await;
    locate(&rig).await;
    settled(&rig, &[("error", 0.0), ("lRB", 2.0), ("rRB", 3.0)]).await;
    said(&rig, "no error").await;
}

/// A locate after the H blades went to `l`, `r`.
async fn locate_at(rig: &Rig, l: f64, r: f64) {
    rig.hsc.set("H-1", |m| {
        m.a = (800.0 + 400.0 * l) as i32;
        m.b = (800.0 + 400.0 * r) as i32;
    });
    put_hsc(rig, "locate", "1").await;
}

/// The H readbacks and targets after a locate read blades `l`, `r`, with
/// lRB reading `l_rb`.
async fn h_read(rig: &Rig, l: f64, r: f64, l_rb: f64) {
    settled(
        rig,
        &[
            ("l", l),
            ("r", r),
            ("lRB", l_rb),
            ("rRB", r),
            ("width", l + r),
            ("h0", (r - l) / 2.0),
            ("widthRB", l + r),
            ("h0RB", (r - l) / 2.0),
        ],
    )
    .await;
}

/// A locate's readbacks and targets are its own reading, though the
/// previous locate's lRB echo lands inside it (C
/// defect).
#[epics_base_rs::epics_test]
async fn a_late_readback_echo_leaves_the_locate_at_its_reading() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    // The boot locate's lRB echo is in.
    task::sleep(Duration::from_millis(5000)).await;
    locate_at(&rig, 1.5, 2.0).await;
    settled(&rig, &[("widthRB", 3.5)]).await;
    // Under a 3 s lRB echo delay and a 2 s rRB put delay, this locate puts
    // lRB before the 1.5 echo lands and reads it after.
    locate_at(&rig, 1.25, 2.5).await;
    h_read(&rig, 1.25, 2.5, 1.25).await;
}

/// A client's lRB put landing inside a locate is dropped: the targets and
/// the gap and center readbacks are the locate's reading, where C took the
/// put (C defect). lRB keeps the put until the next
/// locate, as in C.
#[epics_base_rs::epics_test]
async fn a_readback_put_inside_a_locate_is_dropped() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    locate_at(&rig, 1.25, 2.5).await;
    assert!(eventually(|| v(&rig, "lRB") == 1.25).await);
    // Under a 2 s rRB put delay, the put lands between the locate's lRB put
    // and its reads.
    task::sleep(Duration::from_millis(500)).await;
    put_hsc(&rig, "lRB", "3").await;
    h_read(&rig, 1.25, 2.5, 3.0).await;
}

/// `DEBUG_PRINT1`'s header names the program (`seqPVmacros.h:228-231`).
///
/// C defect fixed: C never assigned `SNLtaskName` and printed it, NULL,
/// with `%s`.
#[epics_base_rs::epics_test]
async fn debug_lines_name_the_program() {
    if let Some(out) = rig::child_output() {
        let stdout = String::from_utf8(out.stdout).unwrap();
        let line = stdout
            .lines()
            .find(|l| l.ends_with("WRITE_HSC: <!ALL P>"))
            .expect("no WRITE_HSC: <!ALL P> line");
        assert!(line.contains(",hsc1,10> "), "{line}");
        return;
    }
    let pre = [IDS[0], IDS[1], ("T:hsc1:debug", "10")];
    let rig = rig::start(&xia_slit, "xia_slit.db", HV, h1, &pre).await;
    booted(&rig).await;
}

/// The moves and kills sent after the first `from` commands.
fn orders(rig: &Rig, from: usize) -> Vec<String> {
    let seen = rig.hsc.seen();
    let of_a_move = |c: &&String| c.contains(" M ") || c.ends_with(" K");
    seen[from..].iter().filter(of_a_move).cloned().collect()
}

/// H comes to rest with its blades at `l` and `r`, and all four targets say
/// so.
async fn h_at(rig: &Rig, l: f64, r: f64) {
    settled(
        rig,
        &[
            ("l", l),
            ("r", r),
            ("h0", (r - l) / 2.0),
            ("width", l + r),
            ("lRB", l),
            ("rRB", r),
            ("hBusy", 0.0),
            ("h_Busy", 0.0),
        ],
    )
    .await;
}

/// [`h_at`] for V.
async fn v_at(rig: &Rig, b: f64, t: f64) {
    settled(
        rig,
        &[
            ("b", b),
            ("t", t),
            ("v0", (t - b) / 2.0),
            ("height", b + t),
            ("bRB", b),
            ("tRB", t),
            ("vBusy", 0.0),
            ("v_Busy", 0.0),
        ],
    )
    .await;
}

async fn ms(ms: u64) {
    // not-a-wait: how long a client waits between two puts
    task::sleep(Duration::from_millis(ms)).await;
}

/// Milliseconds between two puts: less than a pass, a pass, a reading, a
/// poll.
const GAPS: [u64; 10] = [0, 1, 2, 5, 10, 15, 25, 50, 100, 250];

/// A controller that is off at boot gives no origin and no limits. They are
/// read once it answers, before its positions are shown and before a move.
#[epics_base_rs::epics_test]
async fn a_controller_off_at_boot_is_read_when_it_answers() {
    if rig::rerun() {
        return;
    }
    let mut rig = rig::start(
        &xia_slit,
        "xia_slit.db",
        HV,
        |hsc| {
            h1(hsc);
            hsc.set_silent(true);
        },
        IDS,
    )
    .await;
    rig.silence();
    said(&rig, "communications error").await;
    put_hsc(&rig, "l", "3").await;
    said(&rig, "H origin or limits not read").await;
    settled(&rig, &[("l", 0.0), ("h_Busy", 0.0)]).await;
    rig.answer().await;
    read_again(&rig).await;
    h_at(&rig, 1.0, 2.0).await;
    v_at(&rig, 0.0, 0.0).await;
    settled(&rig, &[("error", 0.0), ("l.LOPR", -2.0), ("l.HOPR", 10.0)]).await;
    put_hsc(&rig, "l", "3").await;
    h_at(&rig, 3.0, 2.0).await;
    assert_eq!(orders(&rig, 1), ["!H-1 M 2000 1600"]);
}

/// A new hID has an origin of its own.
#[epics_base_rs::epics_test]
async fn a_new_id_is_read_before_it_moves() {
    if rig::rerun() {
        return;
    }
    let rig = rig::start(&xia_slit, "xia_slit.db", &["H-1", "H-2", "V-1"], h1, IDS).await;
    booted(&rig).await;
    h_at(&rig, 1.0, 2.0).await;
    let n = rig.hsc.seen().len();
    rig.hsc.set("H-2", |m| (m.a, m.b) = (600, 800));
    put_hsc(&rig, "hID", "H-2").await;
    h_at(&rig, 0.5, 1.0).await;
    put_hsc(&rig, "l", "1.5").await;
    h_at(&rig, 1.5, 1.0).await;
    assert_eq!(orders(&rig, n), ["!ALL K", "!ALL K", "!H-2 M 1000 800"]);
}

/// A new hOrient changes which blade each motor is.
#[epics_base_rs::epics_test]
async fn a_new_orientation_swaps_the_targets() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    h_at(&rig, 1.0, 2.0).await;
    let n = rig.hsc.seen().len();
    put_hsc(&rig, "hOrient", "1").await;
    h_at(&rig, 2.0, 1.0).await;
    put_hsc(&rig, "l", "2.5").await;
    h_at(&rig, 2.5, 1.0).await;
    assert_eq!(orders(&rig, n), ["!ALL K", "!ALL K", "!H-1 M 1200 1800"]);
}

/// A module that is not on the chain leaves the other axis its moves.
#[epics_base_rs::epics_test]
async fn a_missing_axis_leaves_the_other_its_moves() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let rig = rig::start(&xia_slit, "xia_slit.db", &["H-1"], h1, IDS).await;
    // V-1 is asked one question.
    init_sent(&rig, BOOT_SEEN.len() - 8).await;
    h_at(&rig, 1.0, 2.0).await;
    put_hsc(&rig, "t", "1").await;
    said(&rig, "V origin or limits not read").await;
    settled(&rig, &[("t", 0.0), ("v_Busy", 0.0), ("error", 18.0)]).await;
    put_hsc(&rig, "l", "1.5").await;
    h_at(&rig, 1.5, 2.0).await;
    assert_eq!(orders(&rig, 1), ["!H-1 M 1400 1600"]);
}

/// A refused target puts all four of its axis back: the other blade of a
/// refused center does not go along with the next move.
#[epics_base_rs::epics_test]
async fn a_refused_center_leaves_both_blades() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    put_hsc(&rig, "h0", "4").await;
    said(&rig, "H soft limits exceeded").await;
    h_at(&rig, 1.0, 2.0).await;
    put_hsc(&rig, "v0", "4").await;
    said(&rig, "V soft limits exceeded").await;
    v_at(&rig, 0.0, 0.0).await;
    put_hsc(&rig, "l", "1.5").await;
    h_at(&rig, 1.5, 2.0).await;
    put_hsc(&rig, "t", "1").await;
    v_at(&rig, 0.0, 1.0).await;
    let n = BOOT_SEEN.len();
    assert_eq!(orders(&rig, n), ["!H-1 M 1400 1600", "!V-1 M 800 400"]);
}

/// A stop is the last word on the targets put before it, whether they are
/// taken, sent or neither when it comes.
#[epics_base_rs::epics_test]
async fn nothing_put_before_a_stop_is_sent_after_it() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    for gap in [0, 1, 2, 5, 10, 25, 100] {
        let n = rig.hsc.seen().len();
        put_hsc(&rig, "l", "1.5").await;
        put_hsc(&rig, "t", "1").await;
        ms(gap).await;
        put_hsc(&rig, "stop", "1").await;
        assert!(eventually(|| rig.hsc.seen()[n..].contains(&"!ALL K".into())).await);
        epics_base_rs::stderr_println!("{gap} ms");
        let l = f64::from(rig.hsc.module("H-1").a - 800) / 400.0;
        let t = f64::from(rig.hsc.module("V-1").a - 400) / 400.0;
        h_at(&rig, l, 2.0).await;
        v_at(&rig, 0.0, t).await;
        put_hsc(&rig, "l", "1").await;
        h_at(&rig, 1.0, 2.0).await;
        put_hsc(&rig, "t", "0").await;
        v_at(&rig, 0.0, 0.0).await;
        let orders = orders(&rig, n);
        let (_, after) = orders.split_at(orders.iter().position(|o| o == "!ALL K").unwrap());
        assert!(!after.contains(&"!H-1 M 1400 1600".into()), "{after:?}");
        assert!(!after.contains(&"!V-1 M 800 400".into()), "{after:?}");
    }
}

#[epics_base_rs::epics_test]
async fn each_stop_is_taken() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    let n = rig.hsc.seen().len();
    for stops in 1..=3 {
        put_hsc(&rig, "stop", "1").await;
        assert!(eventually(|| orders(&rig, n).len() >= stops).await);
        assert_eq!(orders(&rig, n), vec!["!ALL K"; stops]);
        settled(&rig, &[("stop", 0.0)]).await;
    }
}

/// Two targets of one axis, put any time apart, are both taken: by one pass
/// or by the next.
#[epics_base_rs::epics_test]
async fn a_put_right_after_another_is_taken() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    for (n, gap) in GAPS.into_iter().enumerate() {
        let (l, r) = [(1.5, 2.5), (1.0, 2.0)][n % 2];
        put_hsc(&rig, "l", &l.to_string()).await;
        ms(gap).await;
        put_hsc(&rig, "r", &r.to_string()).await;
        epics_base_rs::stderr_println!("{gap} ms");
        h_at(&rig, l, r).await;
    }
}

#[epics_base_rs::epics_test]
async fn a_put_right_after_a_refusal_is_taken() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    let mut errors = DbSubscription::subscribe(&rig.db, "T:hsc1:error")
        .await
        .unwrap();
    for (n, gap) in GAPS.into_iter().enumerate() {
        let l = [1.5, 1.0][n % 2];
        put_hsc(&rig, "h0", "5").await;
        posted(&mut errors, 15.0).await;
        ms(gap).await;
        put_hsc(&rig, "l", &l.to_string()).await;
        epics_base_rs::stderr_println!("{gap} ms");
        h_at(&rig, l, 2.0).await;
    }
}

/// The axis is on its way when the second target comes, and there when it is
/// back at the first.
#[epics_base_rs::epics_test]
async fn a_put_during_a_move_is_taken() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|hsc| hsc.set("H-1", |m| m.busy_polls = 1)).await;
    for (n, gap) in GAPS.into_iter().enumerate() {
        let (l, r) = [(1.5, 2.5), (1.0, 2.0)][n % 2];
        put_hsc(&rig, "l", &l.to_string()).await;
        settled(&rig, &[("hBusy", 1.0)]).await;
        ms(gap).await;
        put_hsc(&rig, "r", &r.to_string()).await;
        epics_base_rs::stderr_println!("{gap} ms");
        h_at(&rig, l, r).await;
    }
}

#[epics_base_rs::epics_test]
async fn a_put_during_a_locate_is_taken() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    for (n, gap) in GAPS.into_iter().enumerate() {
        let l = [1.5, 1.0][n % 2];
        put_hsc(&rig, "locate", "1").await;
        ms(gap).await;
        put_hsc(&rig, "l", &l.to_string()).await;
        epics_base_rs::stderr_println!("{gap} ms");
        h_at(&rig, l, 2.0).await;
    }
}

/// `enable` put to 0 while the start waits for the serial record: the start is
/// no later put of 1.
#[epics_base_rs::epics_test]
async fn a_disable_as_the_start_waits_for_the_serial_record_stays() {
    if rig::rerun() {
        return;
    }
    let mut rig = boot(|_| {}).await;
    settled(&rig, &[("init", 0.0)]).await;
    // `port` is put behind `init`, ahead of `enable` and the serial record
    let starts = rig.start_again(&xia_slit, "T:hsc1:port");
    settled(&rig, &[("init", 1.0)]).await;
    let held = rig.hold_port();
    put_hsc(&rig, "enable", "0").await;
    drop(starts);
    settled(&rig, &[("enable", 1.0)]).await;
    put_hsc(&rig, "enable", "0").await;
    drop(held);
    assert!(eventually(|| rig.state() == Some("disable")).await);
    assert_eq!(v(&rig, "enable"), 0.0);
}

/// An ID typed while init waits for the serial record is looked at.
#[epics_base_rs::epics_test]
async fn an_id_typed_as_init_waits_for_the_serial_record_is_checked() {
    if rig::rerun() {
        return;
    }
    let mut rig = boot(|_| {}).await;
    let in_init = rig.start_again(&xia_slit, "T:hsc1:hBusy");
    assert!(eventually(|| rig.state() == Some("init") && v(&rig, "init") == 0.0).await);
    let held = rig.hold_port();
    drop(in_init);
    quiet().await;
    rig.expect_missed_reply();
    put_hsc(&rig, "hID", "bad").await;
    drop(held);
    said(&rig, "H ID not a valid HSC ID").await;
}

/// More puts than the program's queue holds, all inside one pass: one move, to
/// the last of them.
#[epics_base_rs::epics_test]
async fn only_the_last_of_many_puts_is_sent() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    let from = rig.hsc.seen().len();
    let held = rig.hold_port();
    put_hsc(&rig, "locate", "1").await;
    // The pass has begun: it takes the locate back, then asks the controller.
    settled(&rig, &[("locate", 0.0)]).await;
    for n in (0..=120).rev() {
        put_hsc(&rig, "l", &(1.5 + f64::from(n) / 400.0).to_string()).await;
    }
    assert_eq!(rig.hsc.seen().len(), from);
    drop(held);
    h_at(&rig, 1.5, 2.0).await;
    assert_eq!(orders(&rig, from), ["!H-1 M 1400 1600"]);
}

/// The same at the moment the position read goes into the records.
#[epics_base_rs::epics_test]
async fn a_put_while_a_position_is_shown_is_taken() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    let mut blade = DbSubscription::subscribe(&rig.db, "T:hsc1:lRB")
        .await
        .unwrap();
    for n in 0..12 {
        let (read, raw, l) = [(1.25, 1300, 1.5), (0.75, 1100, 1.0)][n % 2];
        rig.hsc.set("H-1", |m| m.a = raw);
        put_hsc(&rig, "locate", "1").await;
        let shown = posted_at(&mut blade, read).await;
        let gap = Duration::from_micros(10 * n as u64);
        while shown.elapsed() < gap {}
        put_hsc(&rig, "l", &l.to_string()).await;
        epics_base_rs::stderr_println!("{gap:?}");
        h_at(&rig, l, 2.0).await;
    }
}

/// The program is inside a pass, and stays there while this is held.
async fn in_a_pass(rig: &Rig) -> Held {
    let pass = rig.hold_at("!ALL P");
    put_hsc(rig, "locate", "1").await;
    pass.arrived().await;
    pass
}

/// A center and a blade that one pass takes are obeyed in the order of their
/// puts: the later one says where its blades go.
#[epics_base_rs::epics_test]
async fn puts_of_one_pass_keep_their_order() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    for (puts, l, r) in [
        ([("h0", "1"), ("l", "1.5")], 1.5, 2.5),
        ([("l", "1.5"), ("h0", "1")], 0.75, 2.75),
        ([("width", "4"), ("r", "1")], 1.5, 1.0),
        ([("r", "1"), ("width", "4")], 2.0, 2.0),
    ] {
        epics_base_rs::stderr_println!("{puts:?}");
        let pass = in_a_pass(&rig).await;
        for (pv, target) in puts {
            put_hsc(&rig, pv, target).await;
        }
        drop(pass);
        h_at(&rig, l, r).await;
        put_hsc(&rig, "l", "1").await;
        h_at(&rig, 1.0, r).await;
        put_hsc(&rig, "r", "2").await;
        h_at(&rig, 1.0, 2.0).await;
    }
}

/// A push button writes 1 and, on its release, 0: that is a stop, also when
/// one pass finds both.
#[epics_base_rs::epics_test]
async fn a_stop_released_at_once_is_taken() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    let pass = in_a_pass(&rig).await;
    let n = rig.hsc.seen().len();
    put_hsc(&rig, "stop", "1").await;
    put_hsc(&rig, "stop", "0").await;
    drop(pass);
    let killed = || rig.hsc.seen()[n..].contains(&"!ALL K".into());
    assert!(eventually(killed).await);
}

/// What a client asks after a stop or a calibration is sent after it, however
/// soon it comes. What was asked before is not.
#[epics_base_rs::epics_test]
async fn a_put_right_after_a_stop_is_taken() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    for (stop, l) in [("stop", 1.0), ("calib", 0.0)] {
        for (n, gap) in [0, 1, 5, 25, 100, 250].into_iter().enumerate() {
            let r = [2.5, 2.0][n % 2];
            let from = rig.hsc.seen().len();
            let pass = in_a_pass(&rig).await;
            put_hsc(&rig, "l", "1.5").await;
            put_hsc(&rig, stop, "1").await;
            drop(pass);
            ms(gap).await;
            put_hsc(&rig, "r", &r.to_string()).await;
            epics_base_rs::stderr_println!("{stop} {gap} ms");
            h_at(&rig, l, r).await;
            let (a, b) = (800.0 + 400.0 * l, 800.0 + 400.0 * r);
            assert!(orders(&rig, from).contains(&format!("!H-1 M {a} {b}")));
        }
    }
}

/// The last stop is the last word also over a put between two stops that one
/// pass takes. The second posts nothing: `stop` is still 1.
#[epics_base_rs::epics_test]
async fn a_put_between_two_stops_is_not_sent() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    for (stop, l, r) in [("stop", 1.0, 2.0), ("calib", 0.0, 0.0)] {
        epics_base_rs::stderr_println!("{stop}");
        let from = rig.hsc.seen().len();
        let pass = in_a_pass(&rig).await;
        put_hsc(&rig, stop, "1").await;
        ms(5).await;
        put_hsc(&rig, "l", "1.5").await;
        ms(5).await;
        put_hsc(&rig, stop, "1").await;
        drop(pass);
        quiet().await;
        h_at(&rig, l, r).await;
        assert!(!orders(&rig, from).iter().any(|c| c.starts_with("!H-1 M")));
    }
}

/// A put soon after a stop or a calibration moves the slit, also one of the value
/// that this has just ended: that one changes nothing in the record.
#[epics_base_rs::epics_test]
async fn a_put_soon_after_a_stop_is_taken() {
    let Some(&(stop, on_the_way, [l, r])) = rig::case_of(&[
        ("stop", false, [1.0, 2.0]),
        ("stop", true, [1.3, 2.0]),
        ("calib", false, [0.0, 0.0]),
    ]) else {
        return;
    };
    let rig = boot(|_| {}).await;
    let puts = ["1.5", "1.25"].map(|again| [0, 50, 150].map(|wait| (Some(again), wait)));
    for (again, wait) in puts.into_iter().flatten().chain([(None, 0)]) {
        epics_base_rs::stderr_println!("{again:?} after {wait} ms");
        put_hsc(&rig, "l", "1").await;
        put_hsc(&rig, "r", "2").await;
        h_at(&rig, 1.0, 2.0).await;
        let from = rig.hsc.seen().len();
        let pass = if on_the_way {
            rig.hsc.set("H-1", |m| m.busy_polls = 1000);
            put_hsc(&rig, "l", "1.5").await;
            assert!(eventually(|| rig.hsc.module("H-1").a == 1400).await);
            rig.hsc.set("H-1", |m| (m.a, m.busy_polls) = (1320, 0));
            None
        } else {
            let pass = in_a_pass(&rig).await;
            put_hsc(&rig, "l", "1.5").await;
            Some(pass)
        };
        put_hsc(&rig, stop, "1").await;
        drop(pass);
        let stops = |c: &String| c.starts_with("!ALL ") && c != "!ALL P";
        assert!(eventually(|| rig.hsc.seen()[from..].iter().any(stops)).await);
        ms(wait).await;
        if let Some(again) = again {
            put_hsc(&rig, "l", again).await;
            h_at(&rig, again.parse().unwrap(), r).await;
        } else {
            let from = rig.hsc.seen().len();
            quiet().await;
            h_at(&rig, l, r).await;
            assert_eq!(orders(&rig, from), [""; 0]);
        }
    }
}

/// A put that a second stop voids is asked again by the same put after it,
/// though the record's value does not change.
#[epics_base_rs::epics_test]
async fn a_put_repeated_after_a_second_stop_is_taken() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    for (stop, r) in [("stop", 2.0), ("calib", 0.0)] {
        epics_base_rs::stderr_println!("{stop}");
        let pass = in_a_pass(&rig).await;
        put_hsc(&rig, "stop", "1").await;
        put_hsc(&rig, "l", "1.5").await;
        let kill = rig.hold_at("!ALL K");
        drop(pass);
        kill.arrived().await;
        put_hsc(&rig, stop, "1").await;
        put_hsc(&rig, "l", "1.5").await;
        drop(kill);
        h_at(&rig, 1.5, r).await;
        put_hsc(&rig, "l", "1").await;
        h_at(&rig, 1.0, r).await;
    }
}

/// After a stop on the way, a target put again at its old value asks for the
/// stopped move again, and a new value goes on top of it, whichever is first.
#[epics_base_rs::epics_test]
async fn a_put_repeated_after_a_stop_is_kept_beside_a_new_one() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    let blades = ([("l", "1.5"), ("r", "2.5")], 1800);
    let slit = ([("h0", "0.75"), ("width", "4")], 1900);
    for ((asked, raw_r), again, l, r) in [
        (blades, [("l", "1.5"), ("r", "3")], 1.5, 3.0),
        (blades, [("r", "3"), ("l", "1.5")], 1.5, 3.0),
        (slit, [("h0", "0.75"), ("width", "5")], 1.75, 3.25),
        (slit, [("width", "5"), ("h0", "0.75")], 1.75, 3.25),
    ] {
        epics_base_rs::stderr_println!("{again:?}");
        put_hsc(&rig, "l", "1").await;
        put_hsc(&rig, "r", "2").await;
        h_at(&rig, 1.0, 2.0).await;
        rig.hsc.set("H-1", |m| m.busy_polls = 1000);
        for (pv, to) in asked {
            put_hsc(&rig, pv, to).await;
        }
        assert!(eventually(|| rig.hsc.module("H-1").b == raw_r).await);
        rig.hsc.set("H-1", |m| {
            (m.a, m.b, m.busy_polls) = (1280, 1720, 0);
        });
        put_hsc(&rig, "stop", "1").await;
        for (pv, to) in again {
            put_hsc(&rig, pv, to).await;
        }
        h_at(&rig, l, r).await;
    }
}

/// After a stop on the way of `r`, a put that leaves `l` where it stands asks
/// for nothing, also when another one was made in between.
#[epics_base_rs::epics_test]
async fn a_put_back_to_the_start_after_a_stop_moves_nothing() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    for _ in 0..3 {
        put_hsc(&rig, "r", "2").await;
        h_at(&rig, 1.0, 2.0).await;
        rig.hsc.set("H-1", |m| m.busy_polls = 1000);
        put_hsc(&rig, "r", "3").await;
        assert!(eventually(|| rig.hsc.module("H-1").b == 2000).await);
        let pass = in_a_pass(&rig).await;
        rig.hsc.set("H-1", |m| (m.b, m.busy_polls) = (1800, 0));
        let from = rig.hsc.seen().len();
        for (pv, to) in [("stop", "1"), ("l", "2"), ("l", "1")] {
            put_hsc(&rig, pv, to).await;
        }
        drop(pass);
        quiet().await;
        h_at(&rig, 1.0, 2.5).await;
        assert_eq!(orders(&rig, from), ["!ALL K"]);
    }
}

/// Two puts that a stop voids are both asked again by the same puts after it.
#[epics_base_rs::epics_test]
async fn two_puts_repeated_after_a_stop_are_taken() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    for (puts, l, r) in [
        ([("l", "1.5"), ("r", "2.5")], 1.5, 2.5),
        ([("h0", "0.75"), ("width", "5")], 1.75, 3.25),
    ] {
        epics_base_rs::stderr_println!("{puts:?}");
        let pass = in_a_pass(&rig).await;
        for (pv, to) in puts {
            put_hsc(&rig, pv, to).await;
        }
        put_hsc(&rig, "stop", "1").await;
        for (pv, to) in puts {
            put_hsc(&rig, pv, to).await;
        }
        drop(pass);
        h_at(&rig, l, r).await;
    }
}

/// A target last processed before a stop says nothing after it: it does not
/// keep another one's repeated put out, nor void it by its own time.
#[epics_base_rs::epics_test]
async fn a_put_repeated_after_a_stop_is_taken_beside_an_older_one() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    let (blade, slit) = (("l", "1.5"), ("h0", "0.75"));
    for (older, put, l, r) in [
        (("r", "2.5"), blade, 1.5, 2.5),
        (("h0.PROC", "1"), blade, 1.5, 2.5),
        (("width.PROC", "1"), blade, 1.5, 2.5),
    ] {
        epics_base_rs::stderr_println!("{older:?}");
        put_hsc(&rig, "l", "1").await;
        put_hsc(&rig, "r", "2").await;
        h_at(&rig, 1.0, 2.0).await;
        rig.hsc.set("H-1", |m| m.busy_polls = 1000);
        put_hsc(&rig, "l", "1.5").await;
        put_hsc(&rig, "r", "2.5").await;
        assert!(eventually(|| rig.hsc.module("H-1").b == 1800).await);
        let pass = in_a_pass(&rig).await;
        rig.hsc.set("H-1", |m| {
            (m.a, m.b, m.busy_polls) = (1280, 1720, 0);
        });
        for (pv, to) in [older, ("stop", "1"), put] {
            put_hsc(&rig, pv, to).await;
        }
        drop(pass);
        h_at(&rig, l, r).await;
    }
    put_hsc(&rig, "l", "1").await;
    put_hsc(&rig, "r", "2").await;
    h_at(&rig, 1.0, 2.0).await;
    let pass = in_a_pass(&rig).await;
    for (pv, to) in [blade, slit, ("stop", "1"), slit] {
        put_hsc(&rig, pv, to).await;
    }
    drop(pass);
    h_at(&rig, 0.75, 2.25).await;
}

/// xia_slit.st's IDLE_POLL_INTERVAL.
const IDLE_POLL: Duration = Duration::from_secs(30);

/// A put refused right after a stop does not leave the axis busy until the
/// idle poll.
#[epics_base_rs::epics_test]
async fn a_put_refused_after_a_stop_ends_its_busy() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|hsc| hsc.set("H-1", |m| m.busy_polls = 1000)).await;
    put_hsc(&rig, "l", "1.5").await;
    settled(&rig, &[("hBusy", 1.0)]).await;
    let pass = in_a_pass(&rig).await;
    let n = rig.hsc.seen().len();
    put_hsc(&rig, "l", "1").await;
    put_hsc(&rig, "b", "0.5").await;
    let kill = rig.hold_at("!H-1 K");
    drop(pass);
    kill.arrived().await;
    // V's move waits for the one of H.
    rig.hsc.set("H-1", |m| m.busy_polls = 0);
    let start = Instant::now();
    for (pv, to) in [("stop", "1"), ("b", "0.5"), ("t", "-2")] {
        put_hsc(&rig, pv, to).await;
    }
    drop(kill);
    v_at(&rig, 0.0, 0.0).await;
    let took = start.elapsed();
    assert!(took < IDLE_POLL, "at rest after {took:?}");
    assert_eq!(orders(&rig, n), ["!H-1 K", "!ALL K"]);
}

/// A position of before the move can come after its `M`. The move is still
/// one to interrupt.
#[epics_base_rs::epics_test]
async fn a_position_of_before_a_move_does_not_hold_the_next_put() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|hsc| hsc.set("H-1", |m| m.busy_polls = 1000)).await;
    let n = rig.hsc.seen().len();
    put_hsc(&rig, "l", "1.5").await;
    assert!(eventually(|| orders(&rig, n).len() == 1).await);
    rig.hsc.send("%H-1 1200 1600 DONE;");
    quiet().await;
    settled(&rig, &[("hBusy", 1.0), ("h_Busy", 1.0)]).await;
    rig.hsc.set("H-1", |m| m.busy_polls = 0);
    put_hsc(&rig, "l", "2").await;
    h_at(&rig, 2.0, 2.0).await;
    assert_eq!(
        orders(&rig, n),
        ["!H-1 M 1400 1600", "!H-1 K", "!H-1 M 1600 1600"]
    );
}

/// The clock was set back between a put and a stop: the put is dated after
/// the stop, and is void.
#[epics_base_rs::epics_test]
async fn a_put_before_the_clock_was_set_back_is_void() {
    if rig::rerun() {
        return;
    }
    let fast = |_| Some(general_time::get_current() + Duration::from_secs(1000));
    general_time::register_event_provider("fast", 1, fast);
    let rig = boot(|_| {}).await;
    for (stop, l, r) in [("stop", 1.0, 2.0), ("calib", 0.0, 0.0)] {
        epics_base_rs::stderr_println!("{stop}");
        let from = rig.hsc.seen().len();
        let pass = in_a_pass(&rig).await;
        put_hsc(&rig, "l.TSE", "1").await;
        put_hsc(&rig, "l", "1.5").await;
        put_hsc(&rig, "l.TSE", "0").await;
        put_hsc(&rig, stop, "1").await;
        drop(pass);
        quiet().await;
        h_at(&rig, l, r).await;
        assert!(!orders(&rig, from).iter().any(|c| c.starts_with("!H-1 M")));
    }
}

/// A calibration asked while one is carried out posts nothing: `calib` is
/// still 1. What was put before it is void all the same.
#[epics_base_rs::epics_test]
async fn a_put_between_two_calibrations_is_not_sent() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    let n = rig.hsc.seen().len();
    let zero = rig.hold_at("!ALL 0 I");
    put_hsc(&rig, "calib", "1").await;
    zero.arrived().await;
    put_hsc(&rig, "l", "1.5").await;
    ms(5).await;
    put_hsc(&rig, "calib", "1").await;
    drop(zero);
    quiet().await;
    h_at(&rig, 0.0, 0.0).await;
    assert_eq!(orders(&rig, n), Vec::<String>::new());
}

/// The release of the stop button is no stop: what was put since the press is
/// sent, also when one pass finds all three.
#[epics_base_rs::epics_test]
async fn a_put_between_press_and_release_of_stop_is_taken() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    let pass = in_a_pass(&rig).await;
    put_hsc(&rig, "r", "2.5").await;
    put_hsc(&rig, "stop", "1").await;
    put_hsc(&rig, "l", "1.5").await;
    put_hsc(&rig, "stop", "0").await;
    drop(pass);
    h_at(&rig, 1.5, 2.0).await;
}

/// A put that is refused for want of the origin has it read again: puts that
/// come faster than the idle poll do not keep the axis out.
#[epics_base_rs::epics_test]
async fn an_axis_is_read_again_while_puts_go_on() {
    if rig::rerun() {
        return;
    }
    let setup = |hsc: &Hsc1| {
        h1(hsc);
        hsc.reply_to("!H-1 R 2", "%H-1 OK");
    };
    let rig = rig::start(&xia_slit, "xia_slit.db", HV, setup, IDS).await;
    // H-1 is asked two questions.
    init_sent(&rig, BOOT_SEEN.len() - 7).await;
    said(&rig, "origin or limits not read").await;
    rig.hsc.reply_to("!H-1 R 2", "%H-1 OK 800");
    let start = Instant::now();
    while v(&rig, "lRB") != 3.0 {
        assert!(start.elapsed() < FACT_BUDGET, "{:?}", s(&rig, "errMsg"));
        put_hsc(&rig, "l", "3").await;
        ms(500).await;
        rig::exit_if_reply_missed();
    }
    h_at(&rig, 3.0, 2.0).await;
}

/// A site's calculation that reads one target when another changes, and
/// processes the one it reads.
const READ_BY_A_CALC: &str = r#"
record(calc, "T:h") { field(INPA, "T:hsc1:h0 PP NMS") field(INPB, "T:hsc1:l CP NMS") }
record(calc, "T:v") { field(INPA, "T:hsc1:v0 PP NMS") field(INPB, "T:hsc1:b CP NMS") }
"#;

/// `h0` and `v0` are processed by a scan.
fn scanned(period: &str) -> String {
    ["h0", "v0"]
        .map(|pv| format!("record(ao, \"T:hsc1:{pv}\") {{ field(SCAN, \"{period}\") }}\n"))
        .concat()
}

/// The program's own loads at start change the targets one by one. A
/// processing of one between them is no put.
async fn a_start_moves_nothing(site: &str) {
    let rig = boot_at_site(site, |hsc| hsc.set("V-1", |m| (m.a, m.b) = (600, 800))).await;
    assert_eq!(orders(&rig, 0), ["!ALL K"]);
    h_at(&rig, 1.0, 2.0).await;
    v_at(&rig, 1.0, 0.5).await;
}

#[epics_base_rs::epics_test]
async fn a_target_read_by_a_calc_moves_nothing_at_start() {
    if rig::rerun() {
        return;
    }
    a_start_moves_nothing(READ_BY_A_CALC).await;
}

#[epics_base_rs::epics_test]
async fn a_scanned_target_moves_nothing_at_start() {
    if rig::rerun() {
        return;
    }
    a_start_moves_nothing(&scanned(".1 second")).await;
}

/// A target that is only processed holds the value of before a client's put of
/// another one. It does not take the put back, at rest or during a move.
async fn puts_are_sent_once(site: &str) {
    let rig = boot_at_site(site, |_| {}).await;
    let n = rig.hsc.seen().len();
    put_hsc(&rig, "l", "1.5").await;
    h_at(&rig, 1.5, 2.0).await;
    put_hsc(&rig, "b", "0.5").await;
    v_at(&rig, 0.5, 0.0).await;
    rig.hsc.set("H-1", |m| m.busy_polls = 1000);
    put_hsc(&rig, "r", "3").await;
    sent(&rig, "!H-1 M 1400 2000").await;
    rig.hsc.set("H-1", |m| m.busy_polls = 0);
    put_hsc(&rig, "l", "1").await;
    h_at(&rig, 1.0, 3.0).await;
    quiet().await;
    assert_eq!(
        orders(&rig, n),
        [
            "!H-1 M 1400 1600",
            "!V-1 M 400 600",
            "!H-1 M 1400 2000",
            "!H-1 K",
            "!H-1 M 1200 2000"
        ]
    );
    h_at(&rig, 1.0, 3.0).await;
    v_at(&rig, 0.5, 0.0).await;
}

#[epics_base_rs::epics_test]
async fn a_target_read_by_a_calc_overrules_no_put() {
    if rig::rerun() {
        return;
    }
    puts_are_sent_once(READ_BY_A_CALC).await;
}

#[epics_base_rs::epics_test]
async fn a_scanned_target_overrules_no_put() {
    if rig::rerun() {
        return;
    }
    // Slower than the poll of a move, which each event puts off, as in C.
    puts_are_sent_once(&scanned(".5 second")).await;
}

/// The command of a move was lost, or the move killed at the front panel: once
/// a position beside the target was read, a put of the same target is a new
/// order. A refused put, or our own load after it, is none.
#[epics_base_rs::epics_test]
async fn a_put_repeated_beside_the_target_is_sent() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    let n = rig.hsc.seen().len();
    let polls = || {
        rig.hsc.seen()[n..]
            .iter()
            .filter(|c| *c == "!ALL P")
            .count()
    };
    rig.hsc.reply_to("!ALL P", "%V-1 400 400 DONE;");
    put_hsc(&rig, "l", "1.5").await;
    assert!(eventually(|| orders(&rig, n).len() == 1).await);
    rig.hsc.send("%H-1 1200 1600 DONE;");
    let read = polls() + 2;
    assert!(eventually(|| polls() >= read).await);
    let mut errors = DbSubscription::subscribe(&rig.db, "T:hsc1:error")
        .await
        .unwrap();
    put_hsc(&rig, "h0", "5").await;
    posted(&mut errors, 15.0).await;
    put_hsc(&rig, "l", "1.5").await;
    let there = "%H-1 1200 1600 DONE;\r\n%V-1 400 400 DONE;";
    rig.hsc.reply_to("!ALL P", there);
    quiet().await;
    h_at(&rig, 1.0, 2.0).await;
    let l = "!H-1 M 1400 1600";
    assert_eq!(orders(&rig, n), [l, "!H-1 K", l]);
}

/// An axis whose blades stand at 1 and 2.
#[derive(Debug, Clone, Copy)]
struct Axis {
    id: &'static str,
    a: &'static str,
    b: &'static str,
}
const H: Axis = Axis {
    id: "H-1",
    a: "l",
    b: "r",
};
const V: Axis = Axis {
    id: "V-1",
    a: "t",
    b: "b",
};

impl Axis {
    async fn boot() -> Rig {
        boot(|hsc| {
            hsc.set("V-1", |m| {
                (m.outer, m.origin, m.a, m.b) = (4800, 800, 1200, 1600)
            })
        })
        .await
    }

    /// [`h_at`] or [`v_at`].
    async fn at(self, rig: &Rig, a: f64, b: f64) {
        match self.id {
            "H-1" => h_at(rig, a, b).await,
            _ => v_at(rig, b, a).await,
        }
    }

    /// Put blade a to 1.5, and hold the program in the `nth` pass after it.
    async fn in_the_pass_after_a_put(self, rig: &Rig, nth: usize) -> Held {
        let mut pass = rig.hold_at("!ALL P");
        put_hsc(rig, self.a, "1.5").await;
        for _ in 1..nth {
            pass.arrived().await;
            put_hsc(rig, "locate", "1").await;
            pass = rig.hold_at("!ALL P");
        }
        pass.arrived().await;
        pass
    }
}

/// A move was lost. The first position beside its target may be of before the
/// move, the second gives the target up: a put of it during either read, or
/// after them, is a new order.
#[epics_base_rs::epics_test]
async fn a_target_put_again_while_it_is_given_up_is_sent() {
    let Some(&(axis, nth, early)) = rig::case_of(&[
        (H, 1, false),
        (H, 2, false),
        (H, 2, true),
        (H, 3, false),
        (V, 1, false),
        (V, 2, false),
        (V, 2, true),
        (V, 3, false),
    ]) else {
        return;
    };
    let rig = Axis::boot().await;
    let n = rig.hsc.seen().len();
    rig.hsc.lose(&format!("!{} M", axis.id));
    let pass = axis
        .in_the_pass_after_a_put(&rig, if early { nth - 1 } else { nth })
        .await;
    let asks = early.then(|| rig.hold("port"));
    let pass = if early {
        // the next pass has begun, and has not asked yet
        put_hsc(&rig, "locate", "1").await;
        drop(pass);
        quiet().await;
        None
    } else {
        Some(pass)
    };
    let mut shown = DbSubscription::subscribe(&rig.db, &format!("T:hsc1:{}", axis.a))
        .await
        .unwrap();
    put_hsc(&rig, axis.a, "1.5").await;
    drop((pass, asks));
    axis.at(&rig, 1.5, 2.0).await;
    quiet().await;
    let mut want = vec![format!("!{} M 1400 1600", axis.id)];
    if nth < 3 {
        want.insert(0, format!("!{} K", axis.id)); // the axis was still busy
    }
    assert_eq!(orders(&rig, n), want);
    while let Ok(post) = shown.try_recv_event() {
        assert_eq!(post.value().as_value().and_then(|v| v.to_f64()), Some(1.5));
    }
}

/// A put of another target during the read that gives one up starts from where
/// the blades are.
#[epics_base_rs::epics_test]
async fn a_second_position_beside_its_target_gives_it_up() {
    let Some(&(axis, put, b)) = rig::case_of(&[
        (H, None, 2.0),
        (H, Some((H.a, "1")), 2.0),
        (H, Some((H.b, "3")), 3.0),
        (V, None, 2.0),
        (V, Some((V.a, "1")), 2.0),
        (V, Some((V.b, "3")), 3.0),
    ]) else {
        return;
    };
    let rig = Axis::boot().await;
    let n = rig.hsc.seen().len();
    rig.hsc.lose(&format!("!{} M", axis.id));
    let pass = axis.in_the_pass_after_a_put(&rig, 2).await;
    if let Some((pv, target)) = put {
        put_hsc(&rig, pv, target).await;
    }
    drop(pass);
    axis.at(&rig, 1.0, b).await;
    quiet().await;
    let sent = (b == 3.0).then(|| format!("!{} M 1200 2000", axis.id));
    assert_eq!(orders(&rig, n), Vec::from_iter(sent));
    axis.at(&rig, 1.0, b).await;
}

/// The position of before a move came first: its target is put again while the
/// one that says it is reached is read.
#[epics_base_rs::epics_test]
async fn a_target_put_again_as_it_is_reached_moves_nothing() {
    let Some(&axis) = rig::case_of(&[H, V]) else {
        return;
    };
    let rig = Axis::boot().await;
    let n = rig.hsc.seen().len();
    let before = "%H-1 1200 1600 DONE;\r\n%V-1 1200 1600 DONE;";
    let stands = format!("%{} 1200", axis.id);
    let reached = before.replace(&stands, &format!("%{} 1400", axis.id));
    rig.hsc.replies_to("!ALL P", &[before, &reached]);
    let pass = axis.in_the_pass_after_a_put(&rig, 2).await;
    put_hsc(&rig, axis.a, "1.5").await;
    drop(pass);
    axis.at(&rig, 1.5, 2.0).await;
    quiet().await;
    assert_eq!(orders(&rig, n), [format!("!{} M 1400 1600", axis.id)]);
    axis.at(&rig, 1.5, 2.0).await;
}

/// A target is processed, and not put, while the read runs that finds its
/// blade moved by hand.
#[epics_base_rs::epics_test]
async fn a_target_processed_as_its_blade_is_moved_by_hand_moves_nothing() {
    let Some(&axis) = rig::case_of(&[H, V]) else {
        return;
    };
    let rig = Axis::boot().await;
    let n = rig.hsc.seen().len();
    rig.hsc.set(axis.id, |m| m.a = 1300);
    let pass = in_a_pass(&rig).await;
    put_hsc(&rig, &format!("{}.PROC", axis.a), "1").await;
    drop(pass);
    axis.at(&rig, 1.25, 2.0).await;
    quiet().await;
    assert_eq!(orders(&rig, n), [""; 0]);
    axis.at(&rig, 1.25, 2.0).await;
}

/// A target processed while its move runs is not sent again by the positions
/// beside it.
#[epics_base_rs::epics_test]
async fn a_target_processed_during_its_move_is_not_sent_again() {
    let Some(&axis) = rig::case_of(&[H, V]) else {
        return;
    };
    let rig = Axis::boot().await;
    let n = rig.hsc.seen().len();
    rig.hsc.set(axis.id, |m| m.busy_polls = 1000);
    put_hsc(&rig, axis.a, "1.5").await;
    assert!(eventually(|| orders(&rig, n).len() == 1).await);
    put_hsc(&rig, &format!("{}.PROC", axis.a), "1").await;
    quiet().await;
    rig.hsc.set(axis.id, |m| {
        *m = Module::new();
        (m.outer, m.origin, m.a, m.b) = (4800, 800, 1200, 1600);
    });
    axis.at(&rig, 1.0, 2.0).await;
    quiet().await;
    assert_eq!(orders(&rig, n), [format!("!{} M 1400 1600", axis.id)]);
}

/// The start of a move is a target like any other while the move runs.
#[epics_base_rs::epics_test]
async fn a_put_back_to_the_start_turns_a_move_back() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|hsc| hsc.set("H-1", |m| m.busy_polls = 1000)).await;
    let n = rig.hsc.seen().len();
    put_hsc(&rig, "l", "1.5").await;
    settled(&rig, &[("hBusy", 1.0)]).await;
    assert!(eventually(|| orders(&rig, n).len() == 1).await);
    quiet().await;
    rig.hsc.set("H-1", |m| m.busy_polls = 0);
    put_hsc(&rig, "l", "1").await;
    h_at(&rig, 1.0, 2.0).await;
    assert_eq!(
        orders(&rig, n),
        ["!H-1 M 1400 1600", "!H-1 K", "!H-1 M 1200 1600"]
    );
}

/// A put of the target in force beside a new one does not end the move of
/// the new one.
#[epics_base_rs::epics_test]
async fn a_put_of_the_same_target_keeps_the_axis_busy() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|hsc| hsc.set("H-1", |m| m.busy_polls = 1000)).await;
    put_hsc(&rig, "l", "1").await;
    put_hsc(&rig, "r", "2.5").await;
    sent(&rig, "!H-1 M 1200 1800").await;
    settled(&rig, &[("hBusy", 1.0), ("h_Busy", 1.0)]).await;
    put_hsc(&rig, "l", "1").await;
    quiet().await;
    settled(&rig, &[("hBusy", 1.0), ("h_Busy", 1.0)]).await;
}

/// The controller refuses a move: the axis is where it was, and says so.
#[epics_base_rs::epics_test]
async fn a_move_the_controller_refuses_ends() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|hsc| {
        hsc.reply_to("!H-1 M 1400 1600", "%H-1 ERROR; 11");
        hsc.reply_to("!V-1 M 800 400", "%V-1 ERROR; 11");
    })
    .await;
    put_hsc(&rig, "l", "1.5").await;
    settled(&rig, &[("h_Busy", 1.0)]).await;
    h_at(&rig, 1.0, 2.0).await;
    put_hsc(&rig, "t", "1").await;
    settled(&rig, &[("v_Busy", 1.0)]).await;
    v_at(&rig, 0.0, 0.0).await;
}

/// What the port did not write is written later: a stop of all before any move,
/// the move of a client unless a stop comes meanwhile. A kill goes before such
/// a move: half of the command may have got through.
///
/// C defect fixed: C took it as sent.
#[epics_base_rs::epics_test]
async fn a_command_that_was_not_written_is_sent_later() {
    const M: &str = "!H-1 M 1400 1600";
    const BACK: &str = "!H-1 M 1300 1600";
    const NO: (&str, &str) = ("", "");
    // refused, put that sends it, put before the next poll, sent then, l
    let Some(&(refused, first, next, want, l)) = rig::case_of(&[
        ("!H-1 M", ("l", "1.5"), NO, &["!H-1 K", M] as &[&str], 1.5),
        ("!H-1 M", ("l", "1.5"), ("stop", "1"), &["!ALL K"], 1.0),
        ("!H-1 K", ("l", "1.25"), NO, &[M, "!H-1 K", BACK], 1.25),
        (
            "!ALL K",
            ("stop", "1"),
            ("l", "1.25"),
            &["!ALL K", BACK],
            1.25,
        ),
        ("!ALL K", ("hID", ""), NO, &["!ALL K"], 1.0),
        ("!ALL K", NO, NO, &["!ALL K"], 1.0),
        ("!ALL 0 I", ("calib", "1"), NO, &["!ALL 0 I"], 0.0),
        (
            "!ALL 0 I",
            ("calib", "1"),
            ("l", "1.5"),
            &["!ALL 0 I", "!H-1 M 1400 800"],
            1.5,
        ),
        ("!ALL 0 I", ("calib", "1"), ("stop", "1"), &["!ALL K"], 1.0),
    ]) else {
        return;
    };
    let at_start = first == NO;
    let rig = boot(|hsc| {
        if at_start {
            hsc.refuse(refused);
        }
    })
    .await;
    let from = if at_start { 0 } else { rig.hsc.seen().len() };
    if refused == "!H-1 K" {
        rig.hsc.set("H-1", |m| m.busy_polls = 1_000_000);
        put_hsc(&rig, "l", "1.5").await;
        settled(&rig, &[("hBusy", 1.0)]).await;
        assert!(eventually(|| orders(&rig, from).len() == 1).await);
        rig.hsc.set("H-1", |m| m.busy_polls = 0);
    }
    if !at_start {
        let held = (next != NO).then(|| rig.hold("locate"));
        rig.hsc.refuse(refused);
        put_hsc(&rig, first.0, first.1).await;
        assert!(eventually(|| rig.hsc.has_refused()).await);
        if next != NO {
            put_hsc(&rig, next.0, next.1).await;
        }
        drop(held);
    }
    let sent = || {
        let mut seen = rig.hsc.seen().split_off(from);
        seen.retain(|c| !c.ends_with(" P") && !c.contains(" R "));
        seen
    };
    let all = eventually(|| sent().len() >= want.len()).await;
    assert!(all, "{:?}", sent());
    if first.0 != "hID" {
        settled(&rig, &[("lRB", l), ("l", l), ("error", 0.0)]).await;
    }
    let done = ["hBusy", "h_Busy", "stop", "calib"].map(|pv| (pv, 0.0));
    settled(&rig, &done).await;
    quiet().await;
    assert_eq!(sent(), want);
}

/// A stop lost with its connection is sent again while the axis still moves,
/// to that axis alone.
///
/// C defect fixed: C let the blades run on.
#[epics_base_rs::epics_test]
async fn a_lost_stop_is_sent_again() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|hsc| hsc.set("H-1", |m| m.busy_polls = 1000)).await;
    put_hsc(&rig, "l", "1.5").await;
    out(&rig, "!H-1 M").await;
    rig.hsc.lose("!ALL K");
    put_hsc(&rig, "stop", "1").await;
    h_at(&rig, 1.5, 2.0).await;
    let mut seen = after_boot(&rig);
    seen.retain(|c| !c.ends_with(" P"));
    assert_eq!(seen, ["!H-1 M 1400 1600", "!H-1 K"]);
}

/// A move asked after a lost stop is not stopped by it.
#[epics_base_rs::epics_test]
async fn a_move_after_a_lost_stop_goes_on() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|hsc| hsc.set("H-1", |m| m.busy_polls = 8)).await;
    put_hsc(&rig, "l", "1.5").await;
    out(&rig, "!H-1 M").await;
    rig.hsc.lose("!ALL K");
    put_hsc(&rig, "stop", "1").await;
    settled(&rig, &[("stop", 0.0)]).await;
    put_hsc(&rig, "l", "1").await;
    h_at(&rig, 1.0, 2.0).await;
    let mut seen = after_boot(&rig);
    seen.retain(|c| !c.ends_with(" P"));
    // The lost stop's, for the first move; the second one runs on for 1.6 s.
    assert_eq!(seen, ["!H-1 M 1400 1600", "!H-1 K", "!H-1 M 1200 1600"]);
}

/// 30 s is the pause after an ID that is none. An init that follows another at
/// once does not begin it: a stop put then would wait that long.
#[epics_base_rs::epics_test]
async fn a_second_init_does_not_hold_the_stop_back() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|hsc| hsc.set("H-1", |m| m.busy_polls = 1_000_000)).await;
    let from = rig.hsc.seen().len();
    put_hsc(&rig, "l", "1.5").await;
    settled(&rig, &[("hBusy", 1.0)]).await;
    put_hsc(&rig, "init", "1").await;
    assert!(eventually(|| rig.state() == Some("init")).await);
    settled(&rig, &[("init", 0.0)]).await;
    put_hsc(&rig, "init", "1").await;
    put_hsc(&rig, "stop", "1").await;
    let asked = Instant::now();
    assert!(eventually(|| orders(&rig, from).iter().any(|c| c == "!ALL K")).await);
    assert!(
        asked.elapsed() < Duration::from_secs(5),
        "{:?}",
        asked.elapsed()
    );
}

/// A stop is not given up while the port is dead for longer than both axes are
/// held to be there, whether the port took it or not.
#[epics_base_rs::epics_test]
async fn a_stop_is_sent_soon_after_the_port_is_back() {
    let Some(&(taken, want)) = rig::case_of(&[(true, "!H-1 K"), (false, "!ALL K")]) else {
        return;
    };
    let mut rig = boot(|hsc| hsc.set("H-1", |m| m.busy_polls = 1_000_000)).await;
    put_hsc(&rig, "l", "1.5").await;
    let moves = || rig.hsc.seen().iter().any(|c| c == "!H-1 M 1400 1600");
    assert!(eventually(moves).await);
    rig.expect_missed_reply();
    if taken {
        rig.hsc.lose("!ALL K");
        put_hsc(&rig, "stop", "1").await;
        assert!(eventually(|| rig.hsc.has_lost()).await);
        rig.hsc.power_off();
    } else {
        rig.hsc.power_off();
        settled(&rig, &[("error", 18.0), ("hBusy", 0.0)]).await;
        put_hsc(&rig, "stop", "1").await;
    }
    settled(&rig, &[("stop", 0.0), ("error", 18.0), ("hBusy", 0.0)]).await;
    let from = rig.hsc.seen().len();
    rig.hsc.power_on();
    assert!(eventually(|| rig.hsc.connected()).await);
    let back = Instant::now();
    let stopped = || rig.hsc.seen()[from..].iter().any(|c| c == want);
    assert!(eventually(stopped).await, "{:?}", rig.hsc.seen());
    assert!(
        back.elapsed() < Duration::from_secs(6),
        "{:?}",
        back.elapsed()
    );
    h_at(&rig, 1.5, 2.0).await;
}

/// An axis that missed an answer is asked again within the idle poll while the
/// other one is silent, and a client's stops or inits do not put that off.
#[epics_base_rs::epics_test]
async fn an_axis_is_asked_again_beside_a_silent_one() {
    let Some(&put) = rig::case_of(&["", "stop", "init"]) else {
        return;
    };
    let setup = |hsc: &Hsc1| {
        h1(hsc);
        hsc.reply_to("!H-1 R 1", "");
    };
    let mut rig = rig::start(&xia_slit, "xia_slit.db", &["H-1"], setup, IDS).await;
    rig.expect_missed_reply();
    assert!(eventually(|| v(&rig, "error") == 18.0).await);
    let missed = rig.hsc.seen_at("!H-1 R 1")[0];
    rig.hsc.reply_to("!H-1 R 1", "%H-1 OK 4800");
    while v(&rig, "hOuterLimitLI") != 4800.0 {
        assert!(missed.elapsed() < FACT_BUDGET, "{:?}", rig.hsc.seen());
        if !put.is_empty() {
            put_hsc(&rig, put, "1").await;
        }
        // not-a-wait: how long a client waits between two puts
        task::sleep(Duration::from_secs(1)).await;
    }
}

/// A stop on a dead port is the first thing written when the port is back. A
/// calibration is not kept: the blades may have been moved by then.
///
/// C defect fixed: C took both as sent.
#[epics_base_rs::epics_test]
async fn a_stop_on_a_dead_port_is_sent_when_it_is_back() {
    // How far the clock is set meanwhile.
    let Some(&hours) = rig::case_of(&[0, 1]) else {
        return;
    };
    let mut rig = boot(|_| {}).await;
    rig.expect_missed_reply();
    rig.hsc.power_off();
    locate_until(&rig, || v(&rig, "error") == 18.0).await;
    put_hsc(&rig, "stop", "1").await;
    put_hsc(&rig, "calib", "1").await;
    settled(&rig, &[("stop", 0.0), ("calib", 0.0), ("error", 18.0)]).await;
    let set = Duration::from_secs(hours * 3600);
    general_time::register_current_provider("set", 1, move || Some(WallTime::now() + set));
    let from = rig.hsc.seen().len();
    rig.hsc.power_on();
    read_again(&rig).await;
    put_hsc(&rig, "l", "1.5").await;
    h_at(&rig, 1.5, 2.0).await;
    let mut seen = rig.hsc.seen().split_off(from);
    assert_eq!(seen[0], "!ALL K");
    seen.retain(|c| !c.ends_with(" P") && !c.contains(" R "));
    assert_eq!(seen, ["!ALL K", "!H-1 M 1400 1600"]);
}

/// A disabled asyn record takes no command, and is in no alarm for it. A stop
/// is sent once it is enabled, a calibration is dropped with an error.
///
/// C defect fixed: C took both as sent.
#[epics_base_rs::epics_test]
async fn a_disabled_asyn_record_takes_no_stop_and_no_calibration() {
    // Put to a slit at rest or right after a move, sent when enabled.
    let Some(&(pv, moving, want)) = rig::case_of(&[
        ("stop", false, &["!ALL K"] as &[&str]),
        ("stop", true, &["!ALL K"]),
        ("calib", true, &[]),
    ]) else {
        return;
    };
    let mut rig = boot(|_| {}).await;
    // The length of the move would count as that of the next command.
    let held = moving.then(|| rig.hold("locate"));
    if moving {
        put_hsc(&rig, "l", "1.5").await;
        assert!(eventually(|| !orders(&rig, BOOT_SEEN.len()).is_empty()).await);
    }
    rig.expect_missed_reply();
    put(&rig.db, "T:asyn.DISA", "1").await;
    let from = rig.hsc.seen().len();
    put_hsc(&rig, pv, "1").await;
    drop(held);
    settled(&rig, &[(pv, 0.0), ("error", 18.0), ("hBusy", 0.0)]).await;
    assert_eq!(rig.hsc.seen()[from..], [""; 0]);
    put(&rig.db, "T:asyn.DISA", "0").await;
    read_again(&rig).await;
    quiet().await;
    let mut seen = rig.hsc.seen().split_off(from);
    seen.retain(|c| !c.ends_with(" P") && !c.contains(" R "));
    assert_eq!(seen, want);
}

/// One asked before the port was tried again brings the owed stop on.
#[epics_base_rs::epics_test]
async fn a_calibration_asked_when_the_port_is_back_is_sent() {
    if rig::rerun() {
        return;
    }
    let mut rig = boot(|_| {}).await;
    rig.expect_missed_reply();
    rig.hsc.power_off();
    locate_until(&rig, || v(&rig, "error") == 18.0).await;
    put_hsc(&rig, "stop", "1").await;
    put_hsc(&rig, "calib", "1").await;
    settled(&rig, &[("stop", 0.0), ("calib", 0.0), ("error", 18.0)]).await;
    let from = rig.hsc.seen().len();
    let program = rig.hold("locate");
    rig.hsc.power_on();
    // The mock has the connection before the port does, and a calibration on a
    // dead port is dropped.
    let connected = || rig.db.get_pv("T:asyn.CNCT").unwrap().to_f64() == Some(1.0);
    assert!(eventually(connected).await);
    put_hsc(&rig, "calib", "1").await;
    // A stop that was on its way at the hold is out, and owed no more.
    rig::run_again_if(rig.hsc.seen().len() != from);
    drop(program);
    settled(&rig, &[("calib", 0.0)]).await;
    let calibrated = || rig.hsc.seen()[from..].iter().any(|c| c == "!ALL 0 I");
    assert!(eventually(calibrated).await, "{:?}", rig.hsc.seen());
    // The program also tries the port by itself, and then reads in between.
    let mut seen = rig.hsc.seen().split_off(from);
    seen.retain(|c| !c.ends_with(" P") && !c.contains(" R "));
    assert_eq!(seen, ["!ALL K", "!ALL 0 I"]);
}

/// A calibration dropped on a dead port keeps none back that the port takes.
#[epics_base_rs::epics_test]
async fn a_calibration_after_a_dropped_one_is_sent() {
    if rig::rerun() {
        return;
    }
    let mut rig = boot(|_| {}).await;
    rig.silence();
    locate_until(&rig, || v(&rig, "error") == 18.0).await;
    let from = rig.hsc.seen().len();
    let calibrations = || {
        let seen = rig.hsc.seen();
        seen[from..].iter().filter(|c| *c == "!ALL 0 I").count()
    };
    rig.hsc.refuse("!ALL 0 I");
    put_hsc(&rig, "calib", "1").await;
    assert!(eventually(|| rig.hsc.has_refused()).await);
    settled(&rig, &[("calib", 0.0), ("error", 18.0)]).await;
    // A late reply leaves one axis not lost yet, and then it is sent.
    rig::run_again_if(calibrations() != 0);
    put_hsc(&rig, "calib", "1").await;
    settled(&rig, &[("calib", 0.0)]).await;
    assert!(eventually(|| calibrations() == 1).await);
}

#[epics_base_rs::epics_test]
async fn a_calibration_after_a_withdrawn_one_is_sent() {
    if rig::rerun() {
        return;
    }
    let mut rig = boot(|_| {}).await;
    rig.hsc.refuse("!ALL 0 I");
    put_hsc(&rig, "calib", "1").await;
    assert!(eventually(|| rig.hsc.has_refused()).await);
    put_hsc(&rig, "calib", "0").await;
    rig.silence();
    locate_until(&rig, || v(&rig, "error") == 18.0).await;
    let from = rig.hsc.seen().len();
    put_hsc(&rig, "calib", "1").await;
    settled(&rig, &[("calib", 0.0)]).await;
    let sent = || rig.hsc.seen()[from..].iter().any(|c| c == "!ALL 0 I");
    assert!(eventually(sent).await);
}

/// The calibration is still being written when the client takes it back.
#[epics_base_rs::epics_test]
async fn a_put_after_a_calibration_taken_back_is_sent() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    let from = rig.hsc.seen().len();
    put_hsc(&rig, "calib", "1").await;
    assert!(eventually(|| rig.hsc.seen()[from..].iter().any(|c| c == "!ALL 0 I")).await);
    put_hsc(&rig, "l", "1.5").await;
    put_hsc(&rig, "calib", "0").await;
    sent(&rig, "!H-1 M 1400 800").await;
}

/// A stop leaves the axis short of its target, which then is where it is.
#[epics_base_rs::epics_test]
async fn a_stopped_move_ends_where_it_is() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|hsc| {
        hsc.set("H-1", |m| m.busy_polls = 1000);
        hsc.set("V-1", |m| m.busy_polls = 1000);
    })
    .await;
    put_hsc(&rig, "l", "1.5").await;
    put_hsc(&rig, "t", "1").await;
    sent(&rig, "!H-1 M ").await;
    sent(&rig, "!V-1 M ").await;
    settled(&rig, &[("h_Busy", 1.0), ("v_Busy", 1.0)]).await;
    rig.hsc.set("H-1", |m| m.a = 1300);
    rig.hsc.set("V-1", |m| m.a = 600);
    put_hsc(&rig, "stop", "1").await;
    h_at(&rig, 1.25, 2.0).await;
    v_at(&rig, 0.0, 0.5).await;
}

/// A move whose command was lost, or that was killed at the front panel, is
/// over: the targets say where the blades are, and the same put moves again.
#[epics_base_rs::epics_test]
async fn a_move_that_ends_elsewhere_is_over() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|hsc| {
        hsc.reply_to("!H-1 M 1400 1600", "%H-1 OK;");
        hsc.reply_to("!V-1 M 800 400", "%V-1 OK;");
        hsc.set("H-1", |m| m.busy_polls = 1000);
    })
    .await;
    let n = rig.hsc.seen().len();
    for sent in 1..=2 {
        put_hsc(&rig, "l", "1.5").await;
        assert!(eventually(|| orders(&rig, n).len() == sent).await);
        h_at(&rig, 1.0, 2.0).await;
    }
    put_hsc(&rig, "t", "1").await;
    assert!(eventually(|| orders(&rig, n).len() == 3).await);
    v_at(&rig, 0.0, 0.0).await;
    put_hsc(&rig, "l", "2").await;
    assert!(eventually(|| orders(&rig, n).len() == 4).await);
    quiet().await;
    settled(&rig, &[("hBusy", 1.0), ("h_Busy", 1.0), ("l", 2.0)]).await;
    rig.hsc.set("H-1", |m| {
        *m = Module::new();
        (m.outer, m.origin, m.a, m.b) = (4800, 800, 1300, 1600);
    });
    h_at(&rig, 1.25, 2.0).await;
    let l = "!H-1 M 1400 1600";
    assert_eq!(
        orders(&rig, n),
        [l, l, "!V-1 M 800 400", "!H-1 M 1600 1600"]
    );
}

/// init waits for a good ID. The moves of the old ones do not run on
/// meanwhile, where no stop is taken.
#[epics_base_rs::epics_test]
async fn a_bad_id_ends_the_moves() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|hsc| {
        hsc.set("H-1", |m| m.busy_polls = 1000);
        hsc.set("V-1", |m| m.busy_polls = 1000);
    })
    .await;
    put_hsc(&rig, "l", "1.5").await;
    put_hsc(&rig, "t", "1").await;
    sent(&rig, "!H-1 M ").await;
    sent(&rig, "!V-1 M ").await;
    settled(&rig, &[("h_Busy", 1.0), ("v_Busy", 1.0)]).await;
    let n = rig.hsc.seen().len();
    put_hsc(&rig, "vID", "H-1").await;
    said(&rig, "H & V IDs must be different").await;
    settled(&rig, &[("hBusy", 0.0), ("h_Busy", 0.0)]).await;
    settled(&rig, &[("vBusy", 0.0), ("v_Busy", 0.0)]).await;
    assert!(eventually(|| orders(&rig, n) == ["!ALL K"]).await);
    put_hsc(&rig, "vID", "V-1").await;
    h_at(&rig, 1.5, 2.0).await;
    v_at(&rig, 0.0, 1.0).await;
}

/// The busy record goes on once and off once, whatever ends the move.
#[epics_base_rs::epics_test]
async fn each_move_is_busy_once() {
    if rig::rerun() {
        return;
    }
    let mut rig = boot(|_| {}).await;
    let mut posts = DbSubscription::subscribe(&rig.db, "T:hsc1:h_Busy")
        .await
        .unwrap();
    let mut posted = || {
        let mut seen: Vec<f64> = Vec::new();
        while let Ok(post) = posts.try_recv_event() {
            seen.extend(post.value().as_value().and_then(|v| v.to_f64()));
        }
        seen.dedup();
        seen
    };
    put_hsc(&rig, "l", "1.5").await;
    h_at(&rig, 1.5, 2.0).await;
    quiet().await;
    assert_eq!(posted(), [1.0, 0.0], "arrived");

    put_hsc(&rig, "h0", "5").await;
    said(&rig, "H soft limits exceeded").await;
    h_at(&rig, 1.5, 2.0).await;
    quiet().await;
    assert_eq!(posted(), [1.0, 0.0], "refused here");

    rig.hsc.reply_to("!H-1 M 1200 1600", "%H-1 ERROR; 11");
    put_hsc(&rig, "l", "1").await;
    settled(&rig, &[("h_Busy", 1.0)]).await;
    h_at(&rig, 1.5, 2.0).await;
    quiet().await;
    assert_eq!(posted(), [1.0, 0.0], "refused by the controller");

    rig.hsc.set("H-1", |m| m.busy_polls = 1000);
    put_hsc(&rig, "l", "2").await;
    sent(&rig, "!H-1 M 1600 1600").await;
    settled(&rig, &[("hBusy", 1.0)]).await;
    rig.hsc.set("H-1", |m| m.a = 1500);
    put_hsc(&rig, "stop", "1").await;
    h_at(&rig, 1.75, 2.0).await;
    quiet().await;
    assert_eq!(posted(), [1.0, 0.0], "stopped");

    put_hsc(&rig, "l", "2.5").await;
    settled(&rig, &[("hBusy", 1.0)]).await;
    rig.silence();
    said(&rig, "communications error").await;
    settled(&rig, &[("hBusy", 0.0), ("h_Busy", 0.0)]).await;
    quiet().await;
    assert_eq!(posted(), [1.0, 0.0], "lost");

    rig.hsc.set("H-1", |m| {
        *m = Module::new();
        (m.outer, m.origin, m.a, m.b) = (4800, 800, 1600, 1600);
    });
    rig.answer().await;
    put_hsc(&rig, "locate", "1").await;
    h_at(&rig, 2.0, 2.0).await;
    quiet().await;
    put_hsc(&rig, "l", "3").await;
    h_at(&rig, 3.0, 2.0).await;
    quiet().await;
    assert_eq!(posted(), [1.0, 0.0], "back");
}

/// Positions past the DRVL or DRVH of each of the eight targets: the record
/// holds its limit, the blades stay. A record's event is posted as disabled
/// once after each put of a client, so each target gets one first.
#[epics_base_rs::epics_test]
async fn a_position_past_the_drive_limits_moves_nothing() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|hsc| {
        hsc.set("V-1", |m| {
            m.outer = 4800;
            m.origin = 800;
            m.a = 1600;
            m.b = 1200;
        })
    })
    .await;
    v_at(&rig, 1.0, 2.0).await;
    let from = rig.hsc.seen().len();
    for (a, b, blades) in [
        (200, 1600, [-1.0, 2.0, 1.75, 0.5]),
        (1600, 200, [2.0, -1.0, -1.75, 0.5]),
        (200, 5000, [-1.0, 10.0, 5.5, 9.0]),
        (5000, 200, [10.0, -1.0, -5.5, 9.0]),
        (200, 200, [-1.0, -1.0, 0.0, 0.0]),
        (5000, 5000, [10.0, 10.0, 0.0, 20.0]),
    ] {
        epics_base_rs::stderr_println!("{a} {b}");
        for (a, b, [low, high, center, gap]) in [(1200, 1600, [1.0, 2.0, 0.5, 3.0]), (a, b, blades)]
        {
            rig.hsc.set("H-1", |m| (m.a, m.b) = (a, b));
            rig.hsc.set("V-1", |m| (m.a, m.b) = (b, a));
            put_hsc(&rig, "locate", "1").await;
            settled(
                &rig,
                &[("l", low), ("r", high), ("h0", center), ("width", gap)],
            )
            .await;
            settled(
                &rig,
                &[("b", low), ("t", high), ("v0", center), ("height", gap)],
            )
            .await;
            quiet().await;
            assert_eq!(orders(&rig, from), [""; 0]);
            settled(&rig, &[("h_Busy", 0.0), ("v_Busy", 0.0)]).await;
            if a == 1200 {
                for pv in ["l", "r", "h0", "width", "b", "t", "v0", "height"] {
                    put_hsc(&rig, pv, &v(&rig, pv).to_string()).await;
                }
                quiet().await;
            }
        }
    }
}

/// A blade past its record's DRVL stays when the other one is asked to move,
/// and goes to the limit when a client asks for that.
#[epics_base_rs::epics_test]
async fn a_put_of_the_drive_limit_is_taken() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    let from = rig.hsc.seen().len();
    rig.hsc.set("H-1", |m| m.a = 200);
    put_hsc(&rig, "locate", "1").await;
    settled(&rig, &[("l", -1.0), ("h0", 1.75)]).await;
    put_hsc(&rig, "r", "3").await;
    settled(&rig, &[("rRB", 3.0), ("h0", 2.25), ("h_Busy", 0.0)]).await;
    put_hsc(&rig, "l", "-1").await;
    h_at(&rig, -1.0, 3.0).await;
    assert_eq!(orders(&rig, from), ["!H-1 M 200 2000", "!H-1 M 400 2000"]);
}

/// What is sent is what the records show: a width, a height or a center takes
/// a blade no further than its own DRVH or DRVL.
#[epics_base_rs::epics_test]
async fn a_slit_move_stops_at_the_drive_limits_of_its_blades() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    for (field, limit) in [
        ("l.DRVH", "1.5"),
        ("l.DRVL", "-0.5"),
        ("t.DRVH", "0.5"),
        ("b.DRVH", "10"),
        ("b.DRVL", "-0.25"),
    ] {
        put_hsc(&rig, field, limit).await;
    }
    let from = rig.hsc.seen().len();
    put_hsc(&rig, "width", "5").await;
    h_at(&rig, 1.5, 3.0).await;
    put_hsc(&rig, "h0", "3").await;
    h_at(&rig, -0.5, 5.25).await;
    put_hsc(&rig, "height", "2").await;
    v_at(&rig, 1.0, 0.5).await;
    put_hsc(&rig, "v0", "1.25").await;
    v_at(&rig, -0.25, 0.5).await;
    let moves = [
        "!H-1 M 1400 2000",
        "!H-1 M 600 2900",
        "!V-1 M 600 800",
        "!V-1 M 600 300",
    ];
    assert_eq!(orders(&rig, from), moves);
}

/// The puts of a client just before and just after the program's own write of a
/// target at its limit: the last one wins, also when it is of the value that
/// the program writes and leaves no monitor of its own. `T:before` and
/// `T:after` make the puts within the program's write, so nothing can be read
/// between them. The program waits for all its write processes, so that must
/// not be the busy record.
#[epics_base_rs::epics_test]
async fn the_last_put_around_our_write_of_the_drive_limit_wins() {
    if rig::rerun() {
        return;
    }
    let site = r#"record(transform, "T:before") {
  field(DISA, "1")
  field(OUTA, "T:hsc1:l PP") field(OUTB, "T:hsc1:l PP")
  field(C, "1") field(OUTC, "T:before.DISA")
}
record(transform, "T:after") {
  field(DISA, "1")
  field(OUTA, "T:hsc1:l PP")
  field(C, "1") field(OUTC, "T:after.DISA")
}"#;
    let rig = boot_at_site(site, |_| {}).await;
    put_hsc(&rig, "l.DRVH", "1").await;
    put_hsc(&rig, "l.DRVL", "-5").await;
    put_hsc(&rig, "l_event.FLNK", "").await;
    put_hsc(&rig, "load_l.SDIS", "T:before PP").await;
    put_hsc(&rig, "load_l.FLNK", "T:after").await;
    for (before, after, last) in [
        (Some(("-1", "-1")), None, -1.0),
        (None, Some("-1"), -1.0),
        (Some(("-1", "0.25")), None, 0.25),
        (Some(("-1", "-1")), Some("0.25"), 0.25),
        (Some(("-1", "1")), None, 1.0),
        (Some(("-1", "-1")), Some("1"), 1.0),
        (Some(("1", "-1")), None, -1.0),
        (Some(("1", "-1")), Some("1"), 1.0),
    ] {
        put_hsc(&rig, "l", "0.5").await;
        put_hsc(&rig, "r", "2").await;
        h_at(&rig, 0.5, 2.0).await;
        quiet().await;
        if let Some((first, second)) = before {
            put(&rig.db, "T:before.A", first).await;
            put(&rig.db, "T:before.B", second).await;
            put(&rig.db, "T:before.DISA", "0").await;
        }
        if let Some(value) = after {
            put(&rig.db, "T:after.A", value).await;
            put(&rig.db, "T:after.DISA", "0").await;
        }
        put_hsc(&rig, "width", "7").await;
        settled(&rig, &[("rRB", 4.25)]).await;
        quiet().await;
        let l = (v(&rig, "l"), v(&rig, "lRB"));
        assert_eq!(l, (last, last), "{before:?}, ours, {after:?}");
    }
}

/// A blade is read past its limit, and a client asks for the limit just before
/// the program writes that value itself: the blade goes there.
#[epics_base_rs::epics_test]
async fn a_put_of_the_drive_limit_just_before_our_write_is_taken() {
    if rig::rerun() {
        return;
    }
    let site = r#"record(transform, "T:before") {
  field(DISA, "1")
  field(A, "1.5") field(OUTA, "T:hsc1:l PP")
  field(C, "1") field(OUTC, "T:before.DISA")
}"#;
    let rig = boot_at_site(site, |_| {}).await;
    put_hsc(&rig, "l.DRVH", "1.5").await;
    put_hsc(&rig, "l_event.FLNK", "").await;
    put_hsc(&rig, "load_l.SDIS", "T:before PP").await;
    put(&rig.db, "T:before.DISA", "0").await;
    locate_at(&rig, 3.0, 2.0).await;
    h_at(&rig, 1.5, 2.0).await;
}

/// The same with a stop between the client's put and the program's own write:
/// the put is older than the stop, so nothing moves.
#[epics_base_rs::epics_test]
async fn a_put_and_a_stop_just_before_our_write_of_the_drive_limit_move_nothing() {
    if rig::rerun() {
        return;
    }
    let site = r#"record(transform, "T:before") {
  field(DISA, "1")
  field(A, "1.5") field(OUTA, "T:hsc1:l PP")
  field(B, "1") field(OUTB, "T:hsc1:stop PP")
  field(C, "1") field(OUTC, "T:before.DISA")
}"#;
    let rig = boot_at_site(site, |_| {}).await;
    put_hsc(&rig, "l.DRVH", "1.5").await;
    put_hsc(&rig, "l_event.FLNK", "").await;
    put_hsc(&rig, "load_l.SDIS", "T:before PP").await;
    put(&rig.db, "T:before.DISA", "0").await;
    let from = rig.hsc.seen().len();
    locate_at(&rig, 3.0, 2.0).await;
    settled(&rig, &[("l", 1.5), ("lRB", 3.0), ("stop", 0.0)]).await;
    quiet().await;
    assert_eq!(v(&rig, "lRB"), 3.0);
    assert!(orders(&rig, from).iter().all(|o| !o.contains(" M ")));
}

/// A client's put lands while an order for another target is taken: the record
/// holds what it made of the target already, so the program must not
/// write it again over the put. `T:put` makes the put when the order is refused.
#[epics_base_rs::epics_test]
async fn a_put_of_the_drive_limit_during_another_order_is_taken() {
    if rig::rerun() {
        return;
    }
    let site = r#"record(transform, "T:put") {
  field(DISA, "1")
  field(A, "1.5") field(OUTA, "T:hsc1:l PP")
  field(C, "1") field(OUTC, "T:put.DISA")
}"#;
    let rig = boot_at_site(site, |_| {}).await;
    put_hsc(&rig, "l.DRVH", "1.5").await;
    put_hsc(&rig, "l_event.FLNK", "").await;
    locate_at(&rig, 3.0, 2.0).await;
    settled(&rig, &[("l", 1.5), ("lRB", 3.0), ("width", 5.0)]).await;
    quiet().await;
    put_hsc(&rig, "error.FLNK", "T:put").await;
    put(&rig.db, "T:put.DISA", "0").await;
    put_hsc(&rig, "width", "1000").await;
    h_at(&rig, 1.5, 2.0).await;
}

/// A slit put during a move, back to where a blade stood past its limit: that
/// is not where it stands any more.
#[epics_base_rs::epics_test]
async fn a_slit_put_during_a_move_stops_at_the_drive_limit() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    put_hsc(&rig, "l.DRVH", "1.5").await;
    locate_at(&rig, 3.0, 2.0).await;
    settled(&rig, &[("lRB", 3.0), ("rRB", 2.0), ("width", 5.0)]).await;
    quiet().await;
    rig.hsc.set("H-1", |m| m.busy_polls = 3);
    let from = rig.hsc.seen().len();
    put_hsc(&rig, "l", "1").await;
    settled(&rig, &[("h_Busy", 1.0)]).await;
    assert!(eventually(|| orders(&rig, from) == ["!H-1 M 1200 1600"]).await);
    put_hsc(&rig, "h0", "-0.5").await;
    put_hsc(&rig, "width", "5").await;
    settled(&rig, &[("lRB", 1.5), ("rRB", 2.0), ("h_Busy", 0.0)]).await;
    quiet().await;
    settled(&rig, &[("l", 1.5), ("lRB", 1.5), ("width", 3.5)]).await;
}

/// A record already at its limit posts nothing for a value past it. A client's
/// put made just after that is a put like any other.
#[epics_base_rs::epics_test]
async fn a_put_while_a_target_past_its_limit_is_shown_is_taken() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    put_hsc(&rig, "l.DRVH", "1").await;
    put_hsc(&rig, "l.DRVL", "-5").await;
    put_hsc(&rig, "width", "5").await;
    ms(50).await;
    put_hsc(&rig, "l", "0.5").await;
    h_at(&rig, 0.5, 3.0).await;
    put_hsc(&rig, "l", "1").await;
    h_at(&rig, 1.0, 3.0).await;
    let from = rig.hsc.seen().len();
    put_hsc(&rig, "width", "7").await;
    ms(50).await;
    put_hsc(&rig, "l", "-3").await;
    said(&rig, "H soft limits exceeded").await;
    quiet().await;
    let orders = orders(&rig, from);
    assert!(!orders.iter().any(|c| c.contains(" M -400 ")), "{orders:?}");
}

/// A record at its limit posts nothing when the program writes a value past
/// it. The last of a client's two puts made then is the client's, also when
/// it is the value of the limit.
#[epics_base_rs::epics_test]
async fn the_last_put_to_a_record_at_its_limit_wins() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    put_hsc(&rig, "l.DRVH", "1").await;
    put_hsc(&rig, "l.DRVL", "-5").await;
    put_hsc(&rig, "l", "0.5").await;
    h_at(&rig, 0.5, 2.0).await;
    put_hsc(&rig, "l", "1").await;
    h_at(&rig, 1.0, 2.0).await;
    for (width, last, right) in [("7", "1", 4.0), ("9", "9", 6.0)] {
        quiet().await;
        put_hsc(&rig, "width", width).await;
        ms(50).await;
        put_hsc(&rig, "l", "-1").await;
        ms(20).await;
        put_hsc(&rig, "l", last).await;
        settled(&rig, &[("rRB", right)]).await;
        quiet().await;
        h_at(&rig, 1.0, right).await;
    }
}

/// The program disables an event only within its own load, which no client's
/// put can enter. Held by hand: the value put is taken all the same.
#[epics_base_rs::epics_test]
async fn a_put_into_a_disabled_event_is_taken() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    for pv in ["l", "r", "h0", "width", "b", "t", "v0", "height"] {
        let set = |r: &str| rig.db.lock_set_of(format!("T:hsc1:{r}")).unwrap().id;
        let load = set(&format!("load_{pv}"));
        assert_eq!([set(pv), set(&format!("{pv}_event"))], [load; 2]);
    }
    put_hsc(&rig, "l", "1.5").await;
    h_at(&rig, 1.5, 2.0).await;
    put_hsc(&rig, "l", "1.5").await;
    put_hsc(&rig, "l_event.DISA", "1").await;
    put_hsc(&rig, "l", "1").await;
    h_at(&rig, 1.0, 2.0).await;
}

/// The program with init's first read sent and no position read yet.
async fn reading_at_start() -> Rig {
    let rig = rig::start(
        &xia_slit,
        "xia_slit.db",
        HV,
        |hsc| {
            h1(hsc);
            hsc.set("V-1", |m| (m.a, m.b) = (600, 800));
        },
        IDS,
    )
    .await;
    assert!(eventually(|| rig.hsc.seen().len() >= 2).await);
    rig
}

/// The first processing of a target ends its UDF alarm, and that posts the
/// value again: no put. At start the record does not show the position yet.
#[epics_base_rs::epics_test]
async fn a_target_first_processed_at_start_moves_nothing() {
    if rig::rerun() {
        return;
    }
    let rig = reading_at_start().await;
    put_hsc(&rig, "h0.PROC", "1").await;
    put_hsc(&rig, "v0.PROC", "1").await;
    booted(&rig).await;
    h_at(&rig, 1.0, 2.0).await;
    v_at(&rig, 1.0, 0.5).await;
    quiet().await;
    assert_eq!(orders(&rig, 0), ["!ALL K"]);
}

/// A client's put before the first position is read is sent after it.
#[epics_base_rs::epics_test]
async fn a_put_while_the_first_position_is_read_is_sent() {
    if rig::rerun() {
        return;
    }
    let rig = reading_at_start().await;
    put_hsc(&rig, "h0", "0.75").await;
    h_at(&rig, 0.75, 2.25).await;
    v_at(&rig, 1.0, 0.5).await;
    assert_eq!(orders(&rig, 0), ["!ALL K", "!H-1 M 1100 1700"]);
}
