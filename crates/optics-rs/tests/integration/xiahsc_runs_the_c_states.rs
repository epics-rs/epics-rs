//! The compiled `xiahsc.st` on `xiahsc.db`, talking to the [`Hsc1`] mock
//! through an asyn record on a `drvAsynIPPort`. The expected values are the
//! ones C xiahsc produced against the same mock and template. There is one
//! case per boundary of the state machine.
//!
//! Where the hand port these cases replace differed from C, the case holds
//! C's behaviour:
//! - The hand port was a serial actor fed by a command channel, and nothing
//!   started it, so no template PV reached it. The program now runs on the
//!   template as `seq xiahsc` runs it.
//! - The hand port stopped at the first ID check that failed and had no
//!   empty-ID check. C makes every check and shows the last failing one's
//!   message, so an empty vID reads `define V ID string`.
//! - The hand port's communications error read `communications error`. C's
//!   reads `communications error: <SEVR>`, and C only gets there through the
//!   asyn record's SEVR after a read times out.

use crate::hsc1_mock;
use crate::hsc1_mock_rig as rig;

use std::time::{Duration, Instant};

use epics_base_rs::runtime::task;
use epics_base_rs::server::database::db_access::DbSubscription;
use epics_base_rs::types::WallTime;
use epics_libcom_rs::runtime::general_time;
use fact_budget::FACT_BUDGET;
use hsc1_mock::{Behind, Hsc1};
use optics_rs::snl::xiahsc::xiahsc;
use rig::{
    Held, Rig, eventually, loaded, posted, posted_at, put, put_hsc, quiet, s, said, said_upon,
    settled, v,
};

const HV: &[&str] = &["H-1", "V-1"];
const IDS: &[(&str, &str)] = &[("T:hsc1:hID", "H-1"), ("T:hsc1:vID", "V-1")];

/// What init sends to the H-1 / V-1 pair.
const BOOT_SEEN: [&str; 9] = [
    "!ALL K", "!H-1 R 1", "!H-1 R 2", "!H-1 R 1", "!V-1 R 1", "!V-1 R 2", "!V-1 R 1", "!H-1 P",
    "!V-1 P",
];

/// H-1 has blades at 1 and 2 (raw 1200 and 1600 against origin 800) and
/// limits -2..10. V-1 keeps the defaults: both blades at 0, limits -1..10.
/// Both answer `P` in the `P <a> <b> DONE;` form xiahsc scans.
fn h1(hsc: &Hsc1) {
    hsc.set("H-1", |m| {
        m.outer = 4800;
        m.origin = 800;
        m.a = 1200;
        m.b = 1600;
        m.echo = true;
    });
    hsc.set("V-1", |m| m.echo = true);
}

async fn seen_n(rig: &Rig, n: usize) {
    assert!(
        eventually(|| rig.hsc.seen().len() >= n).await,
        "sent {:?}",
        rig.hsc.seen()
    );
}

/// Wait for init to send its last command and to load H's targets, then give
/// a command that should not follow the time to show.
async fn booted(rig: &Rig) {
    seen_n(rig, BOOT_SEEN.len()).await;
    loaded(rig, "width").await;
    quiet().await;
}

/// The program on H-1 / V-1 ([`h1`], then `setup`, then the `pre` puts)
/// after init.
async fn boot_with(setup: impl FnOnce(&Hsc1), pre: &[(&str, &str)]) -> Rig {
    let rig = rig::start(
        &xiahsc,
        "xiahsc.db",
        HV,
        |hsc| {
            h1(hsc);
            setup(hsc);
        },
        pre,
    )
    .await;
    booted(&rig).await;
    rig
}

async fn boot(setup: impl FnOnce(&Hsc1)) -> Rig {
    boot_with(setup, IDS).await
}

/// The commands sent after init.
fn after_boot(rig: &Rig) -> Vec<String> {
    rig.hsc.seen()[BOOT_SEEN.len()..].to_vec()
}

/// Wait until a command starting with `prefix` has been sent after init.
async fn sent(rig: &Rig, prefix: &str) {
    assert!(
        eventually(|| after_boot(rig).iter().any(|c| c.starts_with(prefix))).await,
        "no {prefix:?} in {:?}",
        after_boot(rig)
    );
}

/// The program sends `want` after init and nothing more.
async fn sent_only(rig: &Rig, want: &[&str]) {
    seen_n(rig, BOOT_SEEN.len() + want.len()).await;
    quiet().await;
    assert_eq!(after_boot(rig), want);
}

/// The H axis comes to read blades `l` and `r` with no move in progress.
async fn h_axis(rig: &Rig, l: f64, r: f64) {
    settled(
        rig,
        &[
            ("l", l),
            ("r", r),
            ("lRB", l),
            ("rRB", r),
            ("width", l + r),
            ("h0", (r - l) / 2.0),
            ("widthRB", l + r),
            ("h0RB", (r - l) / 2.0),
            ("hBusy", 0.0),
            ("vBusy", 0.0),
            ("error", 0.0),
        ],
    )
    .await;
    said(rig, "no error").await;
}

#[epics_base_rs::epics_test]
async fn init_reads_the_registers_and_sets_the_limits() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    assert_eq!(rig.hsc.seen(), BOOT_SEEN);
    for (pv, c) in [
        ("l.LOPR", -2.0),
        ("l.HOPR", 10.0),
        ("r.LOPR", -2.0),
        ("r.HOPR", 10.0),
        ("width.LOPR", 0.0),
        ("width.HOPR", 20.0),
        ("h0.LOPR", -6.0),
        ("h0.HOPR", 6.0),
        ("t.LOPR", -1.0),
        ("t.HOPR", 10.0),
        ("height.LOPR", 0.0),
        ("height.HOPR", 20.0),
        ("v0.LOPR", -5.5),
        ("v0.HOPR", 5.5),
        ("t", 0.0),
        ("b", 0.0),
        ("tRB", 0.0),
        ("bRB", 0.0),
        ("height", 0.0),
        ("v0", 0.0),
        ("heightRB", 0.0),
        ("v0RB", 0.0),
        ("init", 0.0),
        ("enable", 1.0),
        ("locate", 0.0),
        ("stop", 0.0),
        ("calib", 0.0),
    ] {
        assert_eq!(v(&rig, pv), c, "{pv}");
    }
    h_axis(&rig, 1.0, 2.0).await;
    assert_eq!(s(&rig, "port"), "T:asyn");
}

/// init refuses the pair: error 17 with `msg`, init stays set and nothing
/// is sent.
async fn refused(ids: &[&str], hid: &str, vid: &str, msg: &str) {
    let rig = rig::start(
        &xiahsc,
        "xiahsc.db",
        ids,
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
    refused(HV, "H-1", "H-1", "H & V IDs must be different").await;
}

#[epics_base_rs::epics_test]
async fn an_h_id_that_is_not_an_hsc_id_is_refused() {
    if rig::rerun() {
        return;
    }
    refused(HV, "Q", "V-1", "H ID not a valid HSC ID").await;
}

/// `"%c-%d%s"` needs the hyphen; xia_slit's bare form is not tried here.
#[epics_base_rs::epics_test]
async fn a_bare_serial_number_id_is_refused() {
    if rig::rerun() {
        return;
    }
    refused(
        &["H-1", "V-1", "H1234"],
        "H1234",
        "V-1",
        "H ID not a valid HSC ID",
    )
    .await;
}

/// Both the `V ID not a valid HSC ID` and the empty-ID checks fail; the
/// last message put is the one shown.
#[epics_base_rs::epics_test]
async fn an_empty_v_id_is_refused() {
    if rig::rerun() {
        return;
    }
    refused(HV, "H-1", "", "define V ID string").await;
}

#[epics_base_rs::epics_test]
async fn the_xiahsc_prefixed_id_form_is_taken() {
    if rig::rerun() {
        return;
    }
    let rig = rig::start(
        &xiahsc,
        "xiahsc.db",
        &["XIAHSC-H-1", "V-1"],
        |hsc| {
            hsc.set("XIAHSC-H-1", |m| {
                m.outer = 4800;
                m.origin = 800;
                m.a = 1200;
                m.b = 1600;
                m.echo = true;
            });
            hsc.set("V-1", |m| m.echo = true);
        },
        &[("T:hsc1:hID", "XIAHSC-H-1"), ("T:hsc1:vID", "V-1")],
    )
    .await;
    booted(&rig).await;
    let want: Vec<String> = BOOT_SEEN
        .iter()
        .map(|c| c.replace("H-1", "XIAHSC-H-1"))
        .collect();
    assert_eq!(rig.hsc.seen(), want);
    assert_eq!(v(&rig, "init"), 0.0);
    h_axis(&rig, 1.0, 2.0).await;
}

#[epics_base_rs::epics_test]
async fn a_left_blade_move_sends_both_blades_and_polls_once() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    put_hsc(&rig, "l", "1.5").await;
    sent_only(&rig, &["!H-1 M 1400 1600", "!H-1 P", "!V-1 P"]).await;
    h_axis(&rig, 1.5, 2.0).await;
}

/// hOrient right-left swaps which motor is the left blade.
#[epics_base_rs::epics_test]
async fn a_right_left_axis_swaps_the_blades() {
    if rig::rerun() {
        return;
    }
    let rig = boot_with(
        |_| {},
        &[
            ("T:hsc1:hID", "H-1"),
            ("T:hsc1:vID", "V-1"),
            ("T:hsc1:hOrient", "1"),
        ],
    )
    .await;
    assert_eq!((v(&rig, "lRB"), v(&rig, "rRB")), (2.0, 1.0));
    put_hsc(&rig, "l", "2.5").await;
    sent_only(&rig, &["!H-1 M 1200 1800", "!H-1 P", "!V-1 P"]).await;
    h_axis(&rig, 2.5, 1.0).await;
}

#[epics_base_rs::epics_test]
async fn a_width_move_opens_both_blades_about_the_center() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    put_hsc(&rig, "width", "4").await;
    sent_only(&rig, &["!H-1 M 1400 1800", "!H-1 P", "!V-1 P"]).await;
    h_axis(&rig, 1.5, 2.5).await;
}

#[epics_base_rs::epics_test]
async fn a_height_move_opens_both_v_blades_about_the_center() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    put_hsc(&rig, "height", "2").await;
    sent_only(&rig, &["!V-1 M 800 800", "!H-1 P", "!V-1 P"]).await;
    settled(
        &rig,
        &[
            ("t", 1.0),
            ("b", 1.0),
            ("tRB", 1.0),
            ("bRB", 1.0),
            ("heightRB", 2.0),
            ("v0RB", 0.0),
            ("vBusy", 0.0),
            ("error", 0.0),
        ],
    )
    .await;
    said(&rig, "no error").await;
}

/// With the outer limit at 4000, l.HOPR is 8. A target of 9 is within the
/// record's HOPR of 10, so it is the program that refuses it, puts the
/// target back and sends nothing.
#[epics_base_rs::epics_test]
async fn a_move_past_the_soft_limit_is_refused() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|hsc| hsc.set("H-1", |m| m.outer = 4000)).await;
    assert_eq!(v(&rig, "l.HOPR"), 8.0);
    put_hsc(&rig, "l", "9").await;
    assert!(eventually(|| v(&rig, "error") == 15.0).await);
    quiet().await;
    for (pv, c) in [
        ("l", 1.0),
        ("r", 2.0),
        ("lRB", 1.0),
        ("width", 3.0),
        ("h0", 0.5),
        ("hBusy", 0.0),
    ] {
        assert_eq!(v(&rig, pv), c, "{pv}");
    }
    assert_eq!(s(&rig, "errMsg"), "H soft limits exceeded");
    assert_eq!(rig.hsc.seen(), BOOT_SEEN);
}

/// Three `BUSY;` replies, then `DONE`: the axis is busy until the fourth
/// poll, each 0.25 s apart.
#[epics_base_rs::epics_test]
async fn a_busy_move_polls_until_done() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|hsc| hsc.set("H-1", |m| m.busy_polls = 3)).await;
    put_hsc(&rig, "l", "1.5").await;
    let mut want = vec!["!H-1 M 1400 1600"];
    for _ in 0..4 {
        want.extend(["!H-1 P", "!V-1 P"]);
    }
    sent_only(&rig, &want).await;
    h_axis(&rig, 1.5, 2.0).await;
}

/// A new target while the axis is busy kills that axis only, then moves it
/// again. The readbacks are not taken while it stays busy.
#[epics_base_rs::epics_test]
async fn a_new_target_interrupts_a_busy_move() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|hsc| hsc.set("H-1", |m| m.busy_polls = 1000)).await;
    put_hsc(&rig, "l", "1.5").await;
    sent(&rig, "!H-1 M 1400 1600").await;
    assert_eq!(v(&rig, "hBusy"), 1.0);
    put_hsc(&rig, "l", "2").await;
    sent(&rig, "!H-1 M 1600 1600").await;
    quiet().await;
    let cmds = after_boot(&rig);
    assert_eq!(cmds[0], "!H-1 M 1400 1600");
    let k = cmds.iter().position(|c| c == "!H-1 K").expect("!H-1 K");
    assert_eq!(cmds[k + 1], "!H-1 M 1600 1600");
    assert!(
        cmds[1..k]
            .iter()
            .chain(&cmds[k + 2..])
            .all(|c| c == "!H-1 P" || c == "!V-1 P"),
        "{cmds:?}"
    );
    settled(
        &rig,
        &[
            ("l", 2.0),
            ("r", 2.0),
            ("lRB", 1.0),
            ("rRB", 2.0),
            ("width", 4.0),
            ("h0", 0.0),
            ("widthRB", 3.0),
            ("h0RB", 0.5),
            ("hBusy", 1.0),
            ("vBusy", 0.0),
            ("error", 0.0),
        ],
    )
    .await;
    said(&rig, "no error").await;
}

/// From init on, every `!H-1 P` is answered with `reply`, then a locate is
/// read. `validateResponse` compares the ID from the reply's second byte,
/// then `"%*s %*s %d %d"` must convert two numbers, else
/// `"%*s %*s %s"` reading `BUSY;` sets the axis busy. Anything else
/// changes nothing.
async fn locate_reply(reply: &str, l: f64, r: f64, h_busy: f64) {
    let rig = boot(|_| {}).await;
    rig.hsc.reply_to("!H-1 P", reply);
    put_hsc(&rig, "locate", "1").await;
    // V is asked only once H's reply has been taken.
    sent(&rig, "!V-1 P").await;
    quiet().await;
    assert_eq!(after_boot(&rig)[..2], ["!H-1 P", "!V-1 P"], "{reply:?}");
    assert!(
        after_boot(&rig).iter().all(|c| c.ends_with(" P")),
        "{reply:?} {:?}",
        after_boot(&rig)
    );
    settled(
        &rig,
        &[
            ("l", l),
            ("r", r),
            ("lRB", l),
            ("rRB", r),
            ("width", l + r),
            ("h0", (r - l) / 2.0),
            ("widthRB", l + r),
            ("h0RB", (r - l) / 2.0),
            ("hBusy", h_busy),
            ("vBusy", 0.0),
            ("error", 0.0),
        ],
    )
    .await;
    said(&rig, "no error").await;
}

#[epics_base_rs::epics_test]
async fn a_reply_from_another_module_is_ignored() {
    if rig::rerun() {
        return;
    }
    locate_reply("%V-1 P 2000 2400 DONE;", 1.0, 2.0, 0.0).await;
}

/// The reply's first byte is never compared.
#[epics_base_rs::epics_test]
async fn a_reply_with_another_first_byte_is_taken() {
    if rig::rerun() {
        return;
    }
    locate_reply("XH-1 P 2000 2400 DONE;", 3.0, 4.0, 0.0).await;
}

/// A leading space shifts the ID by one byte, so it no longer matches.
#[epics_base_rs::epics_test]
async fn a_reply_with_a_leading_space_is_ignored() {
    if rig::rerun() {
        return;
    }
    locate_reply(" %H-1 P 2000 2400 DONE;", 1.0, 2.0, 0.0).await;
}

/// Without the echoed `P`, the scan skips `2000` and fails on `DONE;`.
#[epics_base_rs::epics_test]
async fn a_reply_without_the_echoed_command_is_ignored() {
    if rig::rerun() {
        return;
    }
    locate_reply("%H-1 2000 2400 DONE;", 1.0, 2.0, 0.0).await;
}

/// The second `%d` fails on `;2400`, and `2000;2400` is not `BUSY;`.
#[epics_base_rs::epics_test]
async fn a_semicolon_between_the_positions_is_ignored() {
    if rig::rerun() {
        return;
    }
    locate_reply("%H-1 P 2000;2400 DONE;", 1.0, 2.0, 0.0).await;
}

/// `DONE;` is never read.
#[epics_base_rs::epics_test]
async fn a_position_reply_without_done_is_taken() {
    if rig::rerun() {
        return;
    }
    locate_reply("%H-1 P 2000 2400", 3.0, 4.0, 0.0).await;
}

/// `%s` reads `BUSY;` and the trailing word is never read; the busy axis
/// is then polled every 0.25 s.
#[epics_base_rs::epics_test]
async fn a_busy_reply_with_a_trailing_word_sets_the_axis_busy() {
    if rig::rerun() {
        return;
    }
    locate_reply("%H-1 P BUSY; 7", 1.0, 2.0, 1.0).await;
}

/// An axis whose origin does not scan keeps the template's limits. It shows
/// no position and does not move, and leaves the other axis its moves. A
/// locate reads the origin again.
#[epics_base_rs::epics_test]
async fn an_axis_without_its_origin_waits_for_it() {
    if rig::rerun() {
        return;
    }
    let setup = |hsc: &Hsc1| {
        h1(hsc);
        hsc.reply_to("!H-1 R 2", "%H-1 OK");
    };
    let rig = rig::start(&xiahsc, "xiahsc.db", HV, setup, IDS).await;
    said(&rig, "origin or limits not read").await;
    for (pv, c) in [
        ("l.LOPR", -1.0),
        ("l.HOPR", 10.0),
        ("width.HOPR", 20.0),
        ("t.HOPR", 10.0),
        ("error", 18.0),
        ("lRB", 0.0),
        ("rRB", 0.0),
    ] {
        assert_eq!(v(&rig, pv), c, "{pv}");
    }
    let n = rig.hsc.seen().len();
    put_hsc(&rig, "l", "3").await;
    said(&rig, "H origin or limits not read").await;
    settled(&rig, &[("l", 0.0), ("hBusy", 0.0)]).await;
    put_hsc(&rig, "t", "1").await;
    settled(&rig, &[("tRB", 1.0), ("t", 1.0), ("vBusy", 0.0)]).await;
    rig.hsc.reply_to("!H-1 R 2", "%H-1 OK 800");
    put_hsc(&rig, "locate", "1").await;
    h_axis(&rig, 1.0, 2.0).await;
    settled(&rig, &[("l.LOPR", -2.0)]).await;
    put_hsc(&rig, "l", "3").await;
    h_axis(&rig, 3.0, 2.0).await;
    assert_eq!(orders(&rig, n), ["!V-1 M 800 400", "!H-1 M 2000 1600"]);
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
    let rig = rig::start(&xiahsc, "xiahsc.db", HV, setup, IDS).await;
    said(&rig, "origin or limits not read").await;
    settled(&rig, &[("error", 18.0), ("l.LOPR", -1.0)]).await;
    put_hsc(&rig, "init", "1").await;
    h_axis(&rig, 1.0, 2.0).await;
    settled(&rig, &[("l.HOPR", 10.0), ("error", 0.0)]).await;
}

/// An answer to `R 1` that comes twice is no origin, and a controller set up
/// with an origin like that has a slit that cannot open. The numbers are shown
/// while they are what comes, so that a user can tell the two.
#[epics_base_rs::epics_test]
async fn an_origin_not_below_the_outer_limit_is_refused() {
    let Some(&(axis, wrong, shown)) = rig::case_of(&[
        (
            "H",
            "%H-1 OK 4800\r\n%H-1 OK 800",
            "4800 >= outer limit 4800",
        ),
        ("H", "%H-1 OK 5000", "5000 >= outer limit 4800"),
        ("V", "%V-1 OK 4400", "4400 >= outer limit 4400"),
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
        hsc.reply_to(&question, wrong);
    };
    let rig = rig::start(&xiahsc, "xiahsc.db", HV, setup, IDS).await;
    let shown = format!("{axis} origin {shown}");
    said(&rig, &shown).await;
    let limit = format!("{blade}.LOPR");
    settled(&rig, &[("error", 18.0), (&limit, -1.0)]).await;
    let n = rig.hsc.seen().len();
    let refused = format!("{axis} origin or limits not read");
    said_upon(&rig, async || put_hsc(&rig, blade, "3").await, &refused).await;
    settled(&rig, &[(blade, 0.0)]).await;
    said(&rig, &shown).await;
    rig.hsc.reply_to(&question, &format!("%{axis}-1 OK"));
    said(&rig, "origin or limits not read").await;
    rig.hsc
        .reply_to(&question, &format!("%{axis}-1 OK {origin}"));
    said(&rig, "no error").await;
    settled(&rig, &[("error", 0.0), (&limit, low)]).await;
    assert_eq!(orders(&rig, n), [""; 0]);
    put_hsc(&rig, blade, "3").await;
    sent(&rig, mv).await;
}

/// A text that answers another question is no origin, and one before the reply
/// is dropped.
#[epics_base_rs::epics_test]
async fn an_origin_is_taken_from_its_own_reply_only() {
    let Some(&(reply, read)) = rig::case_of(&[
        ("%H-1 P 1200 1600 DONE;", false),
        ("%V-1 OK 600", false),
        ("%H-1 ERROR; 1", false),
        ("%H-1 P 1200 1600 DONE;\r\n%H-1 OK 800", true),
        ("%V-1 OK 600\r\n%H-1 OK 800", true),
    ]) else {
        return;
    };
    let setup = |hsc: &Hsc1| {
        h1(hsc);
        hsc.reply_to("!H-1 R 2", reply);
    };
    let rig = rig::start(&xiahsc, "xiahsc.db", HV, setup, IDS).await;
    if read {
        h_axis(&rig, 1.0, 2.0).await;
        settled(&rig, &[("l.LOPR", -2.0), ("error", 0.0)]).await;
        seen_n(&rig, BOOT_SEEN.len()).await;
        assert_eq!(rig.hsc.seen()[..BOOT_SEEN.len()], BOOT_SEEN);
    } else {
        said(&rig, "origin or limits not read").await;
        settled(&rig, &[("l.LOPR", -1.0), ("lRB", 0.0), ("error", 18.0)]).await;
    }
}

#[epics_base_rs::epics_test]
async fn stop_kills_every_axis() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    put_hsc(&rig, "stop", "1").await;
    sent_only(&rig, &["!ALL K", "!H-1 P", "!V-1 P"]).await;
    assert_eq!(v(&rig, "stop"), 0.0);
}

/// `0 I` sets both motors of every module to their origin.
#[epics_base_rs::epics_test]
async fn calibrate_zeroes_every_axis() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    put_hsc(&rig, "calib", "1").await;
    sent_only(&rig, &["!ALL 0 I", "!H-1 P", "!V-1 P"]).await;
    settled(
        &rig,
        &[
            ("calib", 0.0),
            ("lRB", 0.0),
            ("rRB", 0.0),
            ("l", 0.0),
            ("tRB", 0.0),
        ],
    )
    .await;
}

/// Five seconds in idle without an event is a locate.
#[epics_base_rs::epics_test]
async fn an_idle_program_polls_every_five_seconds() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    sent_only(&rig, &["!H-1 P", "!V-1 P"]).await;
}

/// A silent controller times the H read out. SEVR is then MAJOR, so the V
/// write is skipped, and idle reports error 18 and waits in comm_error.
/// `init` ends the wait, through a full init.
#[epics_base_rs::epics_test]
async fn a_read_timeout_is_a_communications_error_until_init() {
    if rig::rerun() {
        return;
    }
    let mut rig = boot(|_| {}).await;
    rig.silence();
    put_hsc(&rig, "locate", "1").await;
    assert!(eventually(|| v(&rig, "error") == 18.0).await);
    said(&rig, "communications error: 2").await;
    assert_eq!(v(&rig, "init"), 0.0);
    sent_only(&rig, &["!H-1 P"]).await;
    rig.answer().await;
    quiet().await;
    assert_eq!(v(&rig, "error"), 18.0);
    assert_eq!(after_boot(&rig), ["!H-1 P"]);
    put_hsc(&rig, "init", "1").await;
    seen_n(&rig, BOOT_SEEN.len() * 2 + 1).await;
    quiet().await;
    assert_eq!(after_boot(&rig)[1..], BOOT_SEEN);
    assert_eq!(v(&rig, "init"), 0.0);
    h_axis(&rig, 1.0, 2.0).await;
}

/// Disabled, the program sends nothing for a new target. Enabled again, it
/// runs init, and the readback then puts the target back to the blade.
#[epics_base_rs::epics_test]
async fn a_disabled_program_ignores_targets_and_reinits_on_enable() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    put_hsc(&rig, "enable", "0").await;
    assert!(eventually(|| rig.state() == Some("disable")).await);
    put_hsc(&rig, "l", "1.5").await;
    quiet().await;
    assert_eq!(rig.hsc.seen(), BOOT_SEEN);
    assert_eq!(v(&rig, "lRB"), 1.0);
    put_hsc(&rig, "enable", "1").await;
    sent_only(&rig, &BOOT_SEEN).await;
    assert_eq!(v(&rig, "init"), 0.0);
    h_axis(&rig, 1.0, 2.0).await;
}

/// A locate after the H blades went to `l`, `r`.
async fn locate_at(rig: &Rig, l: f64, r: f64) {
    rig.hsc.set("H-1", |m| {
        m.a = (800.0 + 400.0 * l) as i32;
        m.b = (800.0 + 400.0 * r) as i32;
    });
    put_hsc(rig, "locate", "1").await;
}

/// A locate's readbacks and targets are its own reading, though the
/// previous locate's lRB echo lands inside it (C defect).
#[epics_base_rs::epics_test]
async fn a_late_readback_echo_leaves_the_locate_at_its_reading() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    // The boot locate's lRB echo is in.
    task::sleep(Duration::from_millis(5000)).await;
    locate_at(&rig, 1.5, 2.0).await;
    assert!(eventually(|| v(&rig, "lRB") == 1.5).await);
    // Under a 3 s lRB echo delay and a 2 s rRB put delay, the next locate
    // puts lRB before the 1.5 echo lands and reads it after.
    task::sleep(Duration::from_millis(1500)).await;
    locate_at(&rig, 1.25, 2.5).await;
    assert!(eventually(|| v(&rig, "widthRB") != 3.5).await);
    quiet().await;
    h_axis(&rig, 1.25, 2.5).await;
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
    assert!(eventually(|| v(&rig, "widthRB") != 3.0).await);
    settled(
        &rig,
        &[
            ("l", 1.25),
            ("r", 2.5),
            ("lRB", 3.0),
            ("rRB", 2.5),
            ("width", 3.75),
            ("h0", 0.625),
            ("widthRB", 3.75),
            ("h0RB", 0.625),
        ],
    )
    .await;
}

/// A client's lRB put between locates is put back by the next one: the
/// put guards compare against the monitored readback, as in C.
#[epics_base_rs::epics_test]
async fn a_readback_put_between_locates_is_put_back() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    put_hsc(&rig, "lRB", "3").await;
    quiet().await;
    put_hsc(&rig, "locate", "1").await;
    assert!(eventually(|| v(&rig, "lRB") == 1.0).await);
    quiet().await;
    h_axis(&rig, 1.0, 2.0).await;
}

/// [`h_axis`] for V.
async fn v_axis(rig: &Rig, b: f64, t: f64) {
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
        ],
    )
    .await;
}

/// The moves and kills sent after the first `from` commands.
fn orders(rig: &Rig, from: usize) -> Vec<String> {
    let seen = rig.hsc.seen();
    let of_a_move = |c: &&String| c.contains(" M ") || c.ends_with(" K");
    seen[from..].iter().filter(of_a_move).cloned().collect()
}

async fn ms(ms: u64) {
    // not-a-wait: how long a client waits between two puts
    task::sleep(Duration::from_millis(ms)).await;
}

/// Milliseconds between two puts: less than a pass, a pass, a reading, a
/// poll.
const GAPS: [u64; 10] = [0, 1, 2, 5, 10, 15, 25, 50, 100, 250];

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
    settled(&rig, &[("l", 1.0), ("r", 2.0), ("h0", 0.5), ("width", 3.0)]).await;
    put_hsc(&rig, "v0", "4").await;
    said(&rig, "V soft limits exceeded").await;
    v_axis(&rig, 0.0, 0.0).await;
    put_hsc(&rig, "l", "1.5").await;
    h_axis(&rig, 1.5, 2.0).await;
    put_hsc(&rig, "t", "1").await;
    v_axis(&rig, 0.0, 1.0).await;
    said(&rig, "no error").await;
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
    for gap in [0, 1, 2, 5, 10, 25, 100, 250] {
        let n = rig.hsc.seen().len();
        put_hsc(&rig, "l", "1.5").await;
        put_hsc(&rig, "t", "1").await;
        ms(gap).await;
        put_hsc(&rig, "stop", "1").await;
        assert!(eventually(|| rig.hsc.seen()[n..].contains(&"!ALL K".into())).await);
        epics_base_rs::stderr_println!("{gap} ms");
        let l = f64::from(rig.hsc.module("H-1").a - 800) / 400.0;
        let t = f64::from(rig.hsc.module("V-1").a - 400) / 400.0;
        h_axis(&rig, l, 2.0).await;
        v_axis(&rig, 0.0, t).await;
        put_hsc(&rig, "l", "1").await;
        h_axis(&rig, 1.0, 2.0).await;
        put_hsc(&rig, "t", "0").await;
        v_axis(&rig, 0.0, 0.0).await;
        let orders = orders(&rig, n);
        let (_, after) = orders.split_at(orders.iter().position(|o| o == "!ALL K").unwrap());
        assert!(!after.contains(&"!H-1 M 1400 1600".into()), "{after:?}");
        assert!(!after.contains(&"!V-1 M 800 400".into()), "{after:?}");
    }
}

/// Only a change of `stop` is seen, so it is back at 0 for the next one.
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
        h_axis(&rig, l, r).await;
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
        h_axis(&rig, l, 2.0).await;
    }
}

/// The axis is on its way when the second target comes.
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
        h_axis(&rig, l, r).await;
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
        h_axis(&rig, l, 2.0).await;
    }
}

/// More puts than the program's queue holds. Those that come within a pass
/// are one move, to the last of them.
#[epics_base_rs::epics_test]
async fn only_the_last_of_many_puts_is_sent() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    let from = rig.hsc.seen().len();
    let first = Instant::now();
    put_hsc(&rig, "locate", "1").await;
    for n in (0..=120).rev() {
        put_hsc(&rig, "l", &(1.5 + f64::from(n) / 400.0).to_string()).await;
    }
    // A pass that sends a move takes 100 ms; one more follows the last put.
    let passes = first.elapsed().as_millis() / 100 + 2;
    h_axis(&rig, 1.5, 2.0).await;
    let orders = orders(&rig, from);
    assert_eq!(orders.last().unwrap(), "!H-1 M 1400 1600");
    assert!(orders.len() as u128 <= passes, "{orders:?}");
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
        h_axis(&rig, l, 2.0).await;
    }
}

/// The program is inside a pass, and stays there while this is held.
async fn in_a_pass(rig: &Rig) -> Held {
    let t = if v(rig, "t") == 0.0 { "1" } else { "0" };
    let pass = rig.hold_at("!V-1 M ");
    put_hsc(rig, "t", t).await;
    pass.arrived().await;
    pass
}

/// The program is stopped with the left blade at `a`, and does not know so
/// while this is held.
async fn stopped_at(rig: &Rig, a: i32) -> Held {
    let kill = rig.hold_at("!ALL K");
    put_hsc(rig, "stop", "1").await;
    kill.arrived().await;
    rig.hsc
        .set("H-1", |m| (m.a, m.busy_polls, m.busy_left) = (a, 0, 0));
    rig.hold_at("!H-1 P")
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
        h_axis(&rig, l, r).await;
        put_hsc(&rig, "l", "1").await;
        h_axis(&rig, 1.0, r).await;
        put_hsc(&rig, "r", "2").await;
        h_axis(&rig, 1.0, 2.0).await;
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
            h_axis(&rig, l, r).await;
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
        h_axis(&rig, l, r).await;
        assert!(!orders(&rig, from).iter().any(|c| c.starts_with("!H-1 M")));
    }
}

/// Until the program sees a stop, the record holds the target that this ends,
/// and the same put again is no news.
async fn off_the_void_target(rig: &Rig, l: f64) {
    assert!(eventually(|| v(rig, "l") != l).await);
}

/// A put soon after a stop or a calibration moves the slit, also one of the value
/// that this has just ended.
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
        h_axis(&rig, 1.0, 2.0).await;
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
            if again == "1.5" {
                off_the_void_target(&rig, 1.5).await;
            }
            put_hsc(&rig, "l", again).await;
            h_axis(&rig, again.parse().unwrap(), r).await;
        } else {
            let from = rig.hsc.seen().len();
            quiet().await;
            h_axis(&rig, l, r).await;
            assert_eq!(orders(&rig, from), [""; 0]);
        }
    }
}

/// A put carried out before a stop or a calibration is not sent again after it,
/// though the position shown then changes the value and the alarm of its record.
#[epics_base_rs::epics_test]
async fn a_put_carried_out_before_a_stop_is_not_sent_again() {
    let Some(&(stop, by_hand, [l, r], order)) = rig::case_of(&[
        ("stop", 1320, [1.3, 2.0], "!ALL K"),
        ("calib", 1400, [0.0, 0.0], ""),
    ]) else {
        return;
    };
    let rig = boot(|_| {}).await;
    put_hsc(&rig, "l.HIGH", "1.4").await;
    put_hsc(&rig, "l.HSV", "MINOR").await;
    put_hsc(&rig, "l", "1.5").await;
    h_axis(&rig, 1.5, 2.0).await;
    settled(&rig, &[("l", 1.5), ("l.SEVR", 1.0)]).await;
    let pass = in_a_pass(&rig).await;
    let from = rig.hsc.seen().len();
    rig.hsc.set("H-1", |m| m.a = by_hand);
    put_hsc(&rig, stop, "1").await;
    drop(pass);
    h_axis(&rig, l, r).await;
    settled(&rig, &[("l", l), ("l.SEVR", 0.0)]).await;
    quiet().await;
    h_axis(&rig, l, r).await;
    let sent = orders(&rig, from);
    assert_eq!(sent.concat(), order);
}

/// A put that a second stop voids is asked again by the same put after it.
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
        drop(kill);
        off_the_void_target(&rig, 1.5).await;
        put_hsc(&rig, "l", "1.5").await;
        h_axis(&rig, 1.5, r).await;
        put_hsc(&rig, "l", "1").await;
        h_axis(&rig, 1.0, r).await;
    }
}

/// A stop ends the move to a target that is processed all the time: such a
/// processing after the stop is no put. A put of a new value is one.
#[epics_base_rs::epics_test]
async fn a_stop_holds_though_the_target_is_processed() {
    let Some(site) = rig::case_of(&[
        r#"record(ao, "T:hsc1:l") { field(SCAN, ".1 second") }"#,
        r#"record(calc, "T:tick") { field(SCAN, ".1 second") field(FLNK, "T:hsc1:l") }"#,
    ]) else {
        return;
    };
    let rig = rig::start_at_site(&xiahsc, "xiahsc.db", site, HV, h1, IDS).await;
    booted(&rig).await;
    for (l, then) in [("1.5", None), ("1.75", None), ("1.5", Some("1.25"))] {
        let from = rig.hsc.seen().len();
        rig.hsc.set("H-1", |m| m.busy_polls = 1000);
        put_hsc(&rig, "l", l).await;
        assert!(eventually(|| orders(&rig, from).len() == 1).await);
        rig.hsc.set("H-1", |m| (m.a, m.busy_polls) = (1320, 0));
        put_hsc(&rig, "stop", "1").await;
        if let Some(l) = then {
            put_hsc(&rig, "l", l).await;
            h_axis(&rig, l.parse().unwrap(), 2.0).await;
        } else {
            quiet().await;
            h_axis(&rig, 1.3, 2.0).await;
            assert_eq!(orders(&rig, from)[1..], ["!ALL K"]);
        }
    }
}

/// After a stop nothing but a put moves a blade: not a processing of its target,
/// and not a new alarm limit there, however long the position stays unread.
#[epics_base_rs::epics_test]
async fn nothing_but_a_put_moves_a_stopped_blade() {
    let Some(&(silent, pv, value, l)) = rig::case_of(&[
        (false, "l.PROC", "1", 1.3),
        (false, "l.HIGH", "1.4", 1.3),
        (true, "l.PROC", "1", 1.3),
        (true, "l.HIGH", "1.4", 1.3),
        (true, "l", "1.5", 1.5),
    ]) else {
        return;
    };
    let mut rig = boot(|_| {}).await;
    let from = rig.hsc.seen().len();
    rig.hsc.set("H-1", |m| m.busy_polls = 1000);
    put_hsc(&rig, "l", "1.5").await;
    assert!(eventually(|| orders(&rig, from).len() == 1).await);
    rig.hsc.set("H-1", |m| (m.a, m.busy_polls) = (1320, 0));
    if silent {
        rig.silence();
    }
    put_hsc(&rig, "stop", "1").await;
    assert!(eventually(|| orders(&rig, from).len() == 2).await);
    ms(if silent { 1000 } else { 20 }).await;
    put_hsc(&rig, pv, value).await;
    if silent {
        rig.answer().await;
    }
    settled(&rig, &[("l", l), ("lRB", l), ("error", 0.0)]).await;
    quiet().await;
    h_axis(&rig, l, 2.0).await;
    let moves = orders(&rig, from)
        .iter()
        .filter(|c| c.contains(" M "))
        .count();
    assert_eq!(moves, if pv == "l" { 2 } else { 1 });
}

/// What a stop writes into a target stays below its DRVH: cut there it would
/// look like a client's put.
#[epics_base_rs::epics_test]
async fn a_stop_just_below_a_drive_limit_moves_nothing() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    put_hsc(&rig, "l.DRVH", "1.5000000005").await;
    let from = rig.hsc.seen().len();
    rig.hsc.set("H-1", |m| m.busy_polls = 1000);
    put_hsc(&rig, "l", "1.5").await;
    assert!(eventually(|| orders(&rig, from).len() == 1).await);
    rig.hsc.set("H-1", |m| (m.a, m.busy_polls) = (1100, 0));
    put_hsc(&rig, "stop", "1").await;
    settled(&rig, &[("l", 0.75), ("lRB", 0.75), ("error", 0.0)]).await;
    quiet().await;
    assert_eq!(orders(&rig, from)[1..], ["!ALL K"]);
}

/// What a target shows after a stop, until the position is read, is a value like
/// any other once the position is there.
#[epics_base_rs::epics_test]
async fn what_a_target_showed_after_a_stop_can_be_put() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    let from = rig.hsc.seen().len();
    rig.hsc.set("H-1", |m| m.busy_polls = 1000);
    put_hsc(&rig, "l", "1.5").await;
    assert!(eventually(|| orders(&rig, from).len() == 1).await);
    let unread = stopped_at(&rig, 1320).await;
    off_the_void_target(&rig, 1.5).await;
    let showed = v(&rig, "l").to_string();
    drop(unread);
    settled(&rig, &[("l", 1.3), ("lRB", 1.3), ("error", 0.0)]).await;
    put_hsc(&rig, "l", &showed).await;
    settled(&rig, &[("lRB", 1.5), ("hBusy", 0.0)]).await;
    h_axis(&rig, 1.5, 2.0).await;
}

/// A stop sends nothing on that follows a target: until the position is read
/// this shows what it showed, also after a second one, and at rest it is not
/// written at all.
#[epics_base_rs::epics_test]
async fn a_stop_shows_no_position_but_the_true_one() {
    if rig::rerun() {
        return;
    }
    let mut rig = boot(|_| {}).await;
    let mut posts = DbSubscription::subscribe(&rig.db, "T:hsc1:l")
        .await
        .expect("l takes a subscription");
    all_of(&mut posts);
    let from = rig.hsc.seen().len();
    for kills in [1, 2] {
        put_hsc(&rig, "stop", "1").await;
        assert!(eventually(|| orders(&rig, from).len() == kills).await);
    }
    quiet().await;
    assert_eq!(all_of(&mut posts), Vec::<f64>::new());
    rig.hsc.set("H-1", |m| m.busy_polls = 1000);
    put_hsc(&rig, "l", "1.5").await;
    assert!(eventually(|| orders(&rig, from).len() == 3).await);
    rig.hsc.set("H-1", |m| (m.a, m.busy_polls) = (1320, 0));
    rig.silence();
    for kills in [4, 5] {
        put_hsc(&rig, "stop", "1").await;
        assert!(eventually(|| orders(&rig, from).len() == kills).await);
    }
    rig.answer().await;
    settled(&rig, &[("l", 1.3), ("lRB", 1.3)]).await;
    let posted = all_of(&mut posts);
    let [asked, stopped, read] = posted[..] else {
        panic!("{posted:?}")
    };
    assert_eq!((asked, read), (1.5, 1.3));
    assert!((stopped - 1.5).abs() < 1e-6, "{stopped}");
}

/// Something else on the line may have moved an axis that rests, and the stop
/// ends that too: the next move starts from where the blades are then.
#[epics_base_rs::epics_test]
async fn a_put_after_a_stop_at_rest_waits_for_the_position() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    let from = rig.hsc.seen().len();
    rig.hsc.set("H-1", |m| m.b = 1800);
    put_hsc(&rig, "stop", "1").await;
    ms(20).await;
    put_hsc(&rig, "l", "0.5").await;
    assert!(eventually(|| orders(&rig, from).len() == 2).await);
    assert_eq!(orders(&rig, from), ["!ALL K", "!H-1 M 1000 1800"]);
}

/// The same for one right behind the program's own write of the position: the
/// blade was stopped past the drive limit, and stays there.
#[epics_base_rs::epics_test]
async fn a_processing_behind_the_stopped_position_moves_nothing() {
    if rig::rerun() {
        return;
    }
    let site = r#"record(seq, "T:after") { field(DO1, "1") field(LNK1, "T:hsc1:l.PROC PP") }"#;
    let rig = rig::start_at_site(&xiahsc, "xiahsc.db", site, HV, h1, IDS).await;
    booted(&rig).await;
    put_hsc(&rig, "l.DRVH", "1.2").await;
    put_hsc(&rig, "l.DRVL", "-5").await;
    rig.hsc.set("H-1", |m| m.busy_polls = 1000);
    let from = rig.hsc.seen().len();
    put_hsc(&rig, "l", "0.5").await;
    assert!(eventually(|| orders(&rig, from).len() == 1).await);
    let unread = stopped_at(&rig, 1320).await;
    off_the_void_target(&rig, 0.5).await;
    put_hsc(&rig, "l.FLNK", "T:after").await;
    drop(unread);
    settled(&rig, &[("l", 1.2), ("lRB", 1.3), ("width", 3.3)]).await;
    quiet().await;
    assert_eq!(orders(&rig, from), ["!H-1 M 1000 1600", "!ALL K"]);

    // The same for a stop at rest, of a blade that something else has moved.
    rig.hsc.set("H-1", |m| m.a = 1160);
    put_hsc(&rig, "locate", "1").await;
    settled(&rig, &[("l", 0.9), ("lRB", 0.9), ("width", 2.9)]).await;
    drop(stopped_at(&rig, 1320).await);
    settled(&rig, &[("l", 1.2), ("lRB", 1.3), ("width", 3.3)]).await;
    quiet().await;
    assert_eq!(orders(&rig, from)[2..], ["!ALL K"]);
}

/// An axis given up after a stop refuses the stopped target too, and says so.
#[epics_base_rs::epics_test]
async fn a_lost_axis_refuses_the_stopped_target() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    let from = rig.hsc.seen().len();
    rig.hsc.set("H-1", |m| m.busy_polls = 1000);
    put_hsc(&rig, "l", "1.5").await;
    assert!(eventually(|| orders(&rig, from).len() == 1).await);
    for asked in ["!H-1 P", "!H-1 R 1"] {
        rig.hsc.reply_to(asked, "%H-1 P ERROR; 5");
    }
    put_hsc(&rig, "stop", "1").await;
    said(&rig, "position not read").await;
    for l in ["1.5", "1.5", "1.25"] {
        put_hsc(&rig, "errMsg", "").await;
        put_hsc(&rig, "l", l).await;
        said(&rig, "H origin or limits not read").await;
        quiet().await;
    }
}

/// A target whose MDEL holds back what a stop writes is written again at the
/// next stop.
#[epics_base_rs::epics_test]
async fn a_stop_that_posts_nothing_leaves_the_next_one_whole() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    for mdel in ["0.01", "0"] {
        put_hsc(&rig, "l.MDEL", mdel).await;
        let from = rig.hsc.seen().len();
        rig.hsc.set("H-1", |m| m.busy_polls = 1000);
        put_hsc(&rig, "l", "1.5").await;
        assert!(eventually(|| orders(&rig, from).len() == 1).await);
        let unread = stopped_at(&rig, 1320).await;
        off_the_void_target(&rig, 1.5).await;
        if mdel == "0" {
            put_hsc(&rig, "l", "1.5").await;
        }
        drop(unread);
        let l = if mdel == "0" { 1.5 } else { 1.3 };
        settled(&rig, &[("l", l), ("lRB", l), ("hBusy", 0.0)]).await;
    }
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
        h_axis(&rig, l, r).await;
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
    h_axis(&rig, 0.0, 0.0).await;
    assert_eq!(orders(&rig, n), Vec::<String>::new());
}

/// A put that crosses the program's own write at the end of a calibration is
/// taken, and that write is no put: `T:after` puts `l` as `calib` goes back.
#[epics_base_rs::epics_test]
async fn a_put_at_the_end_of_a_calibration_is_taken() {
    if rig::rerun() {
        return;
    }
    let site = r#"record(calcout, "T:after") {
  field(INPA, "T:hsc1:calib") field(CALC, "A") field(OOPT, "Transition To Zero")
  field(DOPT, "Use OCAL") field(OCAL, "B") field(OUT, "T:hsc1:l PP")
}"#;
    let rig = rig::start_at_site(&xiahsc, "xiahsc.db", site, HV, h1, IDS).await;
    booted(&rig).await;
    put_hsc(&rig, "calib.FLNK", "T:after").await;
    for l in [1.5, 1.25, 1.75, 1.25] {
        put(&rig.db, "T:after.B", &l.to_string()).await;
        let from = rig.hsc.seen().len();
        put_hsc(&rig, "calib", "1").await;
        settled(&rig, &[("calib", 0.0), ("lRB", l), ("hBusy", 0.0)]).await;
        quiet().await;
        h_axis(&rig, l, 0.0).await;
        assert_eq!(orders(&rig, from).len(), 1);
    }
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
    h_axis(&rig, 1.5, 2.0).await;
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
    let rig = rig::start(&xiahsc, "xiahsc.db", HV, setup, IDS).await;
    said(&rig, "origin or limits not read").await;
    rig.hsc.reply_to("!H-1 R 2", "%H-1 OK 800");
    let start = Instant::now();
    while v(&rig, "lRB") != 3.0 {
        assert!(start.elapsed() < FACT_BUDGET, "{:?}", s(&rig, "errMsg"));
        put_hsc(&rig, "l", "3").await;
        ms(500).await;
        rig::exit_if_reply_missed();
    }
    h_axis(&rig, 3.0, 2.0).await;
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
    quiet().await;
    rig.hsc.set("H-1", |m| m.busy_polls = 0);
    put_hsc(&rig, "l", "1").await;
    assert!(eventually(|| orders(&rig, n).len() == 3).await);
    h_axis(&rig, 1.0, 2.0).await;
    assert_eq!(
        orders(&rig, n),
        ["!H-1 M 1400 1600", "!H-1 K", "!H-1 M 1200 1600"]
    );
}

/// Targets of both axes, taken in one pass, are two moves.
#[epics_base_rs::epics_test]
async fn both_axes_move_together() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    let n = rig.hsc.seen().len();
    put_hsc(&rig, "l", "1.5").await;
    put_hsc(&rig, "t", "1").await;
    h_axis(&rig, 1.5, 2.0).await;
    v_axis(&rig, 0.0, 1.0).await;
    assert_eq!(orders(&rig, n), ["!H-1 M 1400 1600", "!V-1 M 800 400"]);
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
    let n = rig.hsc.seen().len();
    put_hsc(&rig, "l", "1.5").await;
    put_hsc(&rig, "t", "1").await;
    assert!(eventually(|| orders(&rig, n).len() == 2).await);
    settled(&rig, &[("hBusy", 1.0), ("vBusy", 1.0)]).await;
    let n = rig.hsc.seen().len();
    put_hsc(&rig, "vID", "H-1").await;
    said(&rig, "H & V IDs must be different").await;
    settled(&rig, &[("hBusy", 0.0), ("vBusy", 0.0)]).await;
    assert!(eventually(|| orders(&rig, n) == ["!ALL K"]).await);
    put_hsc(&rig, "vID", "V-1").await;
    h_axis(&rig, 1.5, 2.0).await;
    v_axis(&rig, 0.0, 1.0).await;
}

/// The busy record ends when all four readbacks show where the slit is.
#[epics_base_rs::epics_test]
async fn a_move_ends_when_its_slit_is_shown() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    for (put, shown) in [
        ("l", [("widthRB", 3.5), ("h0RB", 0.25), ("hBusy", 0.0)]),
        ("t", [("heightRB", 1.5), ("v0RB", 0.75), ("vBusy", 0.0)]),
    ] {
        let order = async || put_hsc(&rig, put, "1.5").await;
        rig::shown_in_turn(&rig, order, &shown).await;
    }
}

/// An axis that answers no position is given up after three locates, and
/// its origin and limits are read again before it is used.
#[epics_base_rs::epics_test]
async fn an_axis_without_a_position_is_read_again() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|hsc| hsc.set("H-1", |m| m.busy_polls = 1000)).await;
    put_hsc(&rig, "l", "1.5").await;
    settled(&rig, &[("hBusy", 1.0)]).await;
    // A client that waits for the end of the move looks at error then.
    let order = async || rig.hsc.reply_to("!H-1 P", "%H-1 P ERROR; 5");
    rig::shown_in_turn(&rig, order, &[("error", 18.0), ("hBusy", 0.0)]).await;
    said(&rig, "position not read").await;
    rig.hsc.set("H-1", |m| (m.origin, m.outer) = (1000, 5000));
    rig.hsc.reply_to("!H-1 P", "%H-1 P 1400 1600 DONE;");
    h_axis(&rig, 1.0, 1.5).await;
    settled(&rig, &[("error", 0.0), ("l.LOPR", -2.5)]).await;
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
    h_axis(&rig, 1.5, 3.0).await;
    put_hsc(&rig, "h0", "3").await;
    h_axis(&rig, -0.5, 5.25).await;
    put_hsc(&rig, "height", "2").await;
    v_axis(&rig, 1.0, 0.5).await;
    put_hsc(&rig, "v0", "1.25").await;
    v_axis(&rig, -0.25, 0.5).await;
    let moves = [
        "!H-1 M 1400 2000",
        "!H-1 M 600 2900",
        "!V-1 M 600 800",
        "!V-1 M 600 300",
    ];
    assert_eq!(orders(&rig, from), moves);
}

/// A blade past its record's DRVH stays, also when the other one is asked to
/// move. Of two puts to it while a new position is shown the last one wins.
#[epics_base_rs::epics_test]
async fn a_position_past_the_drive_limit_moves_nothing() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    put_hsc(&rig, "l.DRVH", "1.5").await;
    let from = rig.hsc.seen().len();
    let mut shown_at = vec![];
    for _ in 0..2 {
        locate_at(&rig, 3.0, 2.0).await;
        settled(&rig, &[("l", 1.5), ("lRB", 3.0), ("width", 5.0)]).await;
        quiet().await;
        let l = rig.db.get_record("T:hsc1:l").unwrap();
        shown_at.push(l.read().common.time);
    }
    assert_eq!(orders(&rig, from), [""; 0]);
    assert_eq!(shown_at[0], shown_at[1], "l was written again");
    put_hsc(&rig, "r", "2.5").await;
    settled(&rig, &[("rRB", 2.5), ("width", 5.5), ("hBusy", 0.0)]).await;
    assert_eq!(orders(&rig, from), ["!H-1 M 2000 1800"]);
    quiet().await;
    locate_at(&rig, 3.5, 2.5).await;
    settled(&rig, &[("lRB", 3.5)]).await;
    ms(20).await;
    put_hsc(&rig, "l", "1").await;
    ms(20).await;
    put_hsc(&rig, "l", "1.5").await;
    quiet().await;
    h_axis(&rig, 1.5, 2.5).await;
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
    settled(&rig, &[("hBusy", 1.0)]).await;
    assert!(eventually(|| orders(&rig, from) == ["!H-1 M 1200 1600"]).await);
    put_hsc(&rig, "h0", "-0.5").await;
    put_hsc(&rig, "width", "5").await;
    settled(&rig, &[("lRB", 1.5), ("rRB", 2.0), ("hBusy", 0.0)]).await;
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
    h_axis(&rig, 0.5, 3.0).await;
    put_hsc(&rig, "l", "1").await;
    h_axis(&rig, 1.0, 3.0).await;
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
    h_axis(&rig, 0.5, 2.0).await;
    put_hsc(&rig, "l", "1").await;
    h_axis(&rig, 1.0, 2.0).await;
    for (width, last, right) in [("7", "1", 4.0), ("9", "9", 6.0)] {
        quiet().await;
        put_hsc(&rig, "width", width).await;
        ms(50).await;
        put_hsc(&rig, "l", "-1").await;
        ms(20).await;
        put_hsc(&rig, "l", last).await;
        settled(&rig, &[("rRB", right)]).await;
        quiet().await;
        h_axis(&rig, 1.0, right).await;
    }
}

/// A client's put made right behind the program's own write of a target at its
/// limit: `T:after` makes it from a callback that the target's processing asks
/// for.
#[epics_base_rs::epics_test]
async fn a_put_right_behind_our_write_of_the_drive_limit_wins() {
    if rig::rerun() {
        return;
    }
    let site = r#"record(seq, "T:after") {
  field(DISA, "1")
  field(LNK1, "T:hsc1:l PP")
  field(DO2, "1") field(LNK2, "T:after.DISA")
}"#;
    let rig = rig::start_at_site(&xiahsc, "xiahsc.db", site, HV, h1, IDS).await;
    booted(&rig).await;
    put_hsc(&rig, "l.DRVH", "1").await;
    put_hsc(&rig, "l.DRVL", "-5").await;
    put_hsc(&rig, "l.FLNK", "T:after").await;
    for last in [0.25, -1.0, 1.0, -1.0, 0.25, -1.0, 0.25] {
        put_hsc(&rig, "l", "0.5").await;
        put_hsc(&rig, "r", "2").await;
        h_axis(&rig, 0.5, 2.0).await;
        quiet().await;
        put(&rig.db, "T:after.DO1", &last.to_string()).await;
        put(&rig.db, "T:after.DISA", "0").await;
        put_hsc(&rig, "width", "7").await;
        settled(&rig, &[("rRB", 4.25)]).await;
        quiet().await;
        h_axis(&rig, last, 4.25).await;
    }
}

/// The program with init's first read sent and no position read yet.
async fn reading_at_start() -> Rig {
    let rig = rig::start(
        &xiahsc,
        "xiahsc.db",
        HV,
        |hsc| {
            h1(hsc);
            hsc.set("V-1", |m| (m.a, m.b) = (600, 800));
        },
        IDS,
    )
    .await;
    seen_n(&rig, 2).await;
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
    h_axis(&rig, 1.0, 2.0).await;
    v_axis(&rig, 1.0, 0.5).await;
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
    h_axis(&rig, 0.75, 2.25).await;
    v_axis(&rig, 1.0, 0.5).await;
    assert_eq!(orders(&rig, 0), ["!ALL K", "!H-1 M 1100 1700"]);
}

/// How far behind the asyn record is, in ms: less than C's waits, between the
/// 0.1 s after a K and the 0.3 s for a reply, more than both, and longer than
/// the idle poll waits.
const BEHIND: [u64; 4] = [100, 250, 500, 6000];

/// Each of `cmds` with a record that is behind to its write and to its end.
fn behind_at(cmds: &[&'static str]) -> Vec<(&'static str, Behind)> {
    let whens = |&cmd| [(cmd, Behind::ToWrite), (cmd, Behind::ToEnd)];
    cmds.iter().flat_map(whens).collect()
}

/// H as [`h1`] has it, and another origin, limit and position for V.
fn unlike_axes(hsc: &Hsc1) {
    h1(hsc);
    hsc.set("V-1", |m| {
        (m.outer, m.origin, m.a, m.b) = (4200, 600, 800, 1200);
    });
}

async fn boot_unlike() -> Rig {
    let rig = rig::start(&xiahsc, "xiahsc.db", HV, unlike_axes, IDS).await;
    loaded(&rig, "width").await;
    loaded(&rig, "height").await;
    rig
}

/// Whatever question of init the record is behind with, each is asked once and
/// has its own answer: at the start, and with V's position as the text before.
#[epics_base_rs::epics_test]
async fn init_asks_once_with_the_record_behind() {
    let cases = behind_at(&BOOT_SEEN);
    let Some(&(cmd, when)) = rig::case_of(&cases) else {
        return;
    };
    let setup = |hsc: &Hsc1| {
        unlike_axes(hsc);
        hsc.record_behind(cmd, when, 500);
    };
    let rig = rig::start(&xiahsc, "xiahsc.db", HV, setup, IDS).await;
    let from_init = |n: usize| {
        let mut seen = rig.hsc.seen();
        let mut kills = seen.iter().enumerate().filter(|(_, c)| *c == "!ALL K");
        let kill = kills.nth(n).map_or(seen.len(), |(at, _)| at);
        seen.split_off(kill)
    };
    for (n, by) in std::iter::once(500).chain(BEHIND).enumerate() {
        if n != 0 {
            rig.hsc.record_behind(cmd, when, by);
            put_hsc(&rig, "init", "1").await;
        }
        assert!(eventually(|| from_init(n).len() >= BOOT_SEEN.len()).await);
        settled(&rig, &[("init", 0.0), ("error", 0.0)]).await;
        h_axis(&rig, 1.0, 2.0).await;
        v_axis(&rig, 1.5, 0.5).await;
        settled(&rig, &[("l.LOPR", -2.0), ("l.HOPR", 10.0)]).await;
        settled(&rig, &[("t.LOPR", -1.5), ("t.HOPR", 9.0)]).await;
        quiet().await;
        let seen = from_init(n);
        let (init, after) = seen.split_at(BOOT_SEEN.len());
        let polls = after.iter().all(|c| c.ends_with(" P"));
        assert!(init == BOOT_SEEN && polls, "init {n}, {by} ms: {seen:?}");
    }
}

/// The moves of both axes, put together, are sent once each, whichever command
/// the record is behind with.
#[epics_base_rs::epics_test]
async fn a_move_is_sent_once_with_the_record_behind() {
    let cases = behind_at(&["!H-1 M", "!V-1 M", "!H-1 P", "!V-1 P"]);
    let Some(&(cmd, when)) = rig::case_of(&cases) else {
        return;
    };
    let rig = boot_unlike().await;
    for (n, by) in BEHIND.into_iter().enumerate() {
        let (l, t) = [(1.5, 1.0), (1.0, 0.5)][n % 2];
        let from = rig.hsc.seen().len();
        rig.hsc.record_behind(cmd, when, by);
        put_hsc(&rig, "l", &l.to_string()).await;
        put_hsc(&rig, "t", &t.to_string()).await;
        assert!(eventually(|| rig.hsc.met_the_record_behind()).await);
        assert!(eventually(|| orders(&rig, from).len() >= 2).await);
        settled(&rig, &[("hBusy", 0.0), ("vBusy", 0.0)]).await;
        h_axis(&rig, l, 2.0).await;
        v_axis(&rig, 1.5, t).await;
        quiet().await;
        let h = format!("!H-1 M {} 1600", 800.0 + l * 400.0);
        let v = format!("!V-1 M {} 1200", 600.0 + t * 400.0);
        assert_eq!(orders(&rig, from), [h, v], "{by} ms");
    }
}

/// A target put during a move is one kill of its axis and one move.
#[epics_base_rs::epics_test]
async fn a_move_is_turned_once_with_the_record_behind() {
    let cases = behind_at(&["!H-1 K", "!H-1 M", "!H-1 P"]);
    let Some(&(cmd, when)) = rig::case_of(&cases) else {
        return;
    };
    let rig = boot_unlike().await;
    for by in BEHIND {
        let from = rig.hsc.seen().len();
        rig.hsc.set("H-1", |m| m.busy_polls = 1000);
        put_hsc(&rig, "l", "1.5").await;
        assert!(eventually(|| orders(&rig, from).len() == 1).await);
        settled(&rig, &[("hBusy", 1.0)]).await;
        rig.hsc.set("H-1", |m| m.busy_polls = 0);
        rig.hsc.record_behind(cmd, when, by);
        put_hsc(&rig, "l", "1").await;
        assert!(eventually(|| rig.hsc.met_the_record_behind()).await);
        assert!(eventually(|| orders(&rig, from).len() >= 3).await);
        settled(&rig, &[("hBusy", 0.0)]).await;
        h_axis(&rig, 1.0, 2.0).await;
        quiet().await;
        let want = ["!H-1 M 1400 1600", "!H-1 K", "!H-1 M 1200 1600"];
        assert_eq!(orders(&rig, from), want, "{by} ms");
    }
}

/// A stop is one kill, and nothing put before it is sent after it: neither
/// when the record is behind with the kill nor when it is behind with another
/// command as the stop comes.
#[epics_base_rs::epics_test]
async fn a_stop_is_sent_once_with_the_record_behind() {
    let cases = behind_at(&["!ALL K", "!H-1 M", "!H-1 P", "!V-1 P"]);
    let Some(&(cmd, when)) = rig::case_of(&cases) else {
        return;
    };
    let rig = boot_unlike().await;
    rig.hsc.set("H-1", |m| m.busy_polls = 1000);
    for (n, by) in BEHIND.into_iter().enumerate() {
        let l = [1.5, 1.0][n % 2];
        let from = rig.hsc.seen().len();
        rig.hsc.record_behind(cmd, when, by);
        put_hsc(&rig, "l", &l.to_string()).await;
        if cmd == "!ALL K" {
            assert!(eventually(|| orders(&rig, from).len() == 1).await);
        } else {
            assert!(eventually(|| rig.hsc.met_the_record_behind()).await);
        }
        put_hsc(&rig, "t", "3").await;
        put_hsc(&rig, "stop", "1").await;
        assert!(eventually(|| rig.hsc.met_the_record_behind()).await);
        let stopped = || orders(&rig, from).iter().any(|o| o == "!ALL K");
        assert!(
            eventually(stopped).await,
            "{by} ms: {:?}",
            orders(&rig, from)
        );
        settled(&rig, &[("stop", 0.0), ("hBusy", 0.0), ("vBusy", 0.0)]).await;
        quiet().await;
        let l = f64::from(rig.hsc.module("H-1").a - 800) / 400.0;
        let t = f64::from(rig.hsc.module("V-1").a - 600) / 400.0;
        h_axis(&rig, l, 2.0).await;
        v_axis(&rig, 1.5, t).await;
        let orders = orders(&rig, from);
        let of = |start| orders.iter().filter(|o| o.starts_with(start)).count();
        assert!(
            orders.last().unwrap() == "!ALL K"
                && of("!ALL K") == 1
                && of("!H-1") <= 1
                && of("!V-1") <= 1,
            "{by} ms: {orders:?}"
        );
    }
}

/// The program is in comm_error, and says so.
async fn in_comm_error(rig: &Rig) {
    let there = || rig.state() == Some("comm_error") && v(rig, "error") == 18.0;
    assert!(
        eventually(there).await,
        "{:?} {}",
        rig.state(),
        v(rig, "error")
    );
    let said = || s(rig, "errMsg").starts_with("communications error");
    assert!(eventually(said).await, "{}", s(rig, "errMsg"));
}

/// Every value posted since `posts` began.
fn all_of(posts: &mut DbSubscription) -> Vec<f64> {
    let post = || posts.try_recv_event().ok();
    std::iter::from_fn(post)
        .filter_map(|post| post.value().as_value().and_then(|v| v.to_f64()))
        .collect()
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Dead {
    AtTheStart,
    InAMove,
    BeforeAPut,
    BeforeAStop,
}

/// A dead port is error 18 until it is back, and then the program goes on
/// without help: it knows both axes, a move is neither killed nor sent again,
/// and what a client put meanwhile is done.
#[epics_base_rs::epics_test]
async fn a_dead_port_is_tried_until_it_is_back() {
    use Dead::*;
    let Some(&dead) = rig::case_of(&[AtTheStart, InAMove, BeforeAPut, BeforeAStop]) else {
        return;
    };
    let mut rig = if dead == AtTheStart {
        let setup = |hsc: &Hsc1| {
            h1(hsc);
            hsc.power_off();
        };
        rig::start(&xiahsc, "xiahsc.db", HV, setup, IDS).await
    } else {
        boot(|hsc| hsc.set("H-1", |m| m.busy_polls = 1_000_000)).await
    };
    let from = rig.hsc.seen().len();
    if matches!(dead, InAMove | BeforeAStop) {
        put_hsc(&rig, "l", "1.5").await;
        settled(&rig, &[("hBusy", 1.0)]).await;
        assert!(eventually(|| orders(&rig, from).len() == 1).await);
    }
    rig.expect_missed_reply();
    rig.hsc.power_off();
    in_comm_error(&rig).await;
    let mut errors = DbSubscription::subscribe(&rig.db, "T:hsc1:error")
        .await
        .unwrap();
    let mut want = vec!["!H-1 M 1400 1600"];
    let mut l = 1.5;
    match dead {
        AtTheStart => {
            // The next try fails too.
            let held = rig.hold("hBusy");
            assert!(eventually(|| rig.state() == Some("init")).await);
            drop(held);
            in_comm_error(&rig).await;
            want = vec!["!ALL K"];
            l = 1.0;
        }
        InAMove => settled(&rig, &[("hBusy", 1.0)]).await,
        BeforeAPut => put_hsc(&rig, "l", "1.5").await,
        BeforeAStop => {
            put_hsc(&rig, "t", "1").await;
            put_hsc(&rig, "stop", "1").await;
            settled(&rig, &[("stop", 0.0)]).await;
            want.push("!ALL K");
        }
    }
    rig.hsc.set("H-1", |m| (m.busy_polls, m.busy_left) = (0, 0));
    assert_eq!(all_of(&mut errors).iter().find(|e| **e != 18.0), None);
    rig.hsc.power_on();
    assert!(eventually(|| rig.hsc.connected()).await);
    settled(&rig, &[("error", 0.0)]).await;
    h_axis(&rig, l, 2.0).await;
    v_axis(&rig, 0.0, 0.0).await;
    settled(&rig, &[("l.LOPR", -2.0), ("init", 0.0)]).await;
    quiet().await;
    assert_eq!(orders(&rig, from), want);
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
    let starts = rig.start_again(&xiahsc, "T:hsc1:port");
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

/// What the record could not write is written later: the order of a client is
/// neither dropped nor taken as done. A kill goes before such a move: half of
/// the command may have got through.
#[epics_base_rs::epics_test]
async fn a_command_that_was_not_written_is_sent_later() {
    const M: &str = "!H-1 M 1400 1600";
    const BACK: &str = "!H-1 M 1200 1600";
    let both: &[&str] = &["!H-1 K", M, "!V-1 K", "!V-1 M 800 400"];
    // refused, sent from the start on, hBusy posted from the refusal on, l, r
    let Some(&(refused, want, busy, l, r)) = rig::case_of(&[
        ("!H-1 M", both, &[1.0, 0.0] as &[f64], 1.5, 2.0),
        ("!H-1 K", &[M, "!H-1 K", BACK], &[0.0], 1.0, 2.0),
        ("!ALL K", &[M, "!ALL K"], &[0.0], 1.5, 2.0),
        ("!ALL 0 I", &["!ALL 0 I"], &[], 0.0, 0.0),
        (
            "!ALL 0 I",
            &["!ALL 0 I", "!H-1 M 800 1400"],
            &[1.0, 0.0],
            0.0,
            1.5,
        ),
    ]) else {
        return;
    };
    let mut rig = boot(|_| {}).await;
    let from = rig.hsc.seen().len();
    if refused.ends_with(" K") {
        rig.hsc.set("H-1", |m| m.busy_polls = 1_000_000);
        put_hsc(&rig, "l", "1.5").await;
        settled(&rig, &[("hBusy", 1.0)]).await;
        assert!(eventually(|| orders(&rig, from).len() == 1).await);
        rig.hsc.set("H-1", |m| m.busy_polls = 0);
    }
    let mut posts = DbSubscription::subscribe(&rig.db, "T:hsc1:hBusy")
        .await
        .unwrap();
    rig.expect_missed_reply();
    rig.hsc.refuse(refused);
    match refused {
        "!H-1 M" => {
            let pass = rig.hold_at("!H-1 P");
            put_hsc(&rig, "locate", "1").await;
            pass.arrived().await;
            put_hsc(&rig, "l", "1.5").await;
            put_hsc(&rig, "t", "1").await;
            drop(pass);
        }
        "!H-1 K" => put_hsc(&rig, "l", "1").await,
        "!ALL K" => put_hsc(&rig, "stop", "1").await,
        _ => {
            put_hsc(&rig, "calib", "1").await;
            if want.len() > 1 {
                assert!(eventually(|| rig.hsc.has_refused()).await);
                put_hsc(&rig, "r", "1.5").await;
            }
        }
    }
    // A stop is sent again at once.
    if refused != "!ALL K" {
        in_comm_error(&rig).await;
        rig.expect_replies().await;
    }
    let sent = || {
        let mut seen = rig.hsc.seen().split_off(from);
        seen.retain(|c| !c.ends_with(" P") && !c.contains(" R "));
        seen
    };
    let all = eventually(|| sent().len() >= want.len()).await;
    assert!(all, "{:?}", sent());
    settled(&rig, &[("error", 0.0), ("hBusy", 0.0), ("vBusy", 0.0)]).await;
    h_axis(&rig, l, r).await;
    settled(&rig, &[("stop", 0.0), ("calib", 0.0)]).await;
    quiet().await;
    assert_eq!(sent(), want);
    assert_eq!(all_of(&mut posts), busy, "hBusy");
}

/// Where the blades are stopped is not made their zero by what was asked before.
#[epics_base_rs::epics_test]
async fn a_stop_drops_a_calibration_that_was_not_written() {
    if rig::rerun() {
        return;
    }
    let mut rig = boot(|_| {}).await;
    let from = rig.hsc.seen().len();
    rig.expect_missed_reply();
    rig.hsc.refuse("!ALL 0 I");
    put_hsc(&rig, "calib", "1").await;
    in_comm_error(&rig).await;
    settled(&rig, &[("calib", 1.0)]).await;
    rig.expect_replies().await;
    put_hsc(&rig, "stop", "1").await;
    settled(&rig, &[("stop", 0.0), ("calib", 0.0), ("error", 0.0)]).await;
    quiet().await;
    h_axis(&rig, 1.0, 2.0).await;
    let mut seen = rig.hsc.seen().split_off(from);
    seen.retain(|c| !c.ends_with(" P") && !c.contains(" R "));
    assert_eq!(seen, ["!ALL K"]);
}

/// Modules whose position inquiry is as long as the calibration.
const LONG_HV: &[&str] = &["H-100", "V-100"];
const LONG_IDS: &[(&str, &str)] = &[("T:hsc1:hID", "H-100"), ("T:hsc1:vID", "V-100")];

fn h100(hsc: &Hsc1) {
    hsc.set("H-100", |m| {
        m.outer = 4800;
        m.origin = 800;
        m.a = 1200;
        m.b = 1600;
        m.echo = true;
    });
    hsc.set("V-100", |m| m.echo = true);
}

/// A calibration and a stop that the asyn record does not take: sent once it
/// does, and not done before.
const NOT_TAKEN: [(&str, &str, f64, f64); 2] = [
    ("calib", "!ALL 0 I", 0.0, 0.0),
    ("stop", "!ALL K", 1.0, 2.0),
];

async fn sent_when_taken(
    rig: &mut Rig,
    &(pv, command, l, r): &(&str, &str, f64, f64),
    away: impl AsyncFnOnce(),
    back: impl AsyncFnOnce(),
) {
    booted(rig).await;
    rig.expect_missed_reply();
    away().await;
    let from = rig.hsc.seen().len();
    put_hsc(rig, pv, "1").await;
    in_comm_error(rig).await;
    said(rig, "communications error: 2").await;
    if pv == "calib" {
        settled(rig, &[("calib", 1.0)]).await;
    }
    settled(rig, &[("lRB", 1.0), ("rRB", 2.0)]).await;
    assert_eq!(rig.hsc.seen()[from..], [""; 0]);
    back().await;
    rig.expect_replies().await;
    let sent = || {
        let mut seen = rig.hsc.seen().split_off(from);
        seen.retain(|c| c.starts_with("!ALL"));
        seen
    };
    assert!(eventually(|| !sent().is_empty()).await, "{command}");
    settled(rig, &[(pv, 0.0), ("error", 0.0)]).await;
    h_axis(rig, l, r).await;
    quiet().await;
    assert_eq!(sent(), [command]);
}

#[epics_base_rs::epics_test]
async fn a_disabled_asyn_record_takes_no_calibration_and_no_stop() {
    let Some(case) = rig::case_of(&NOT_TAKEN) else {
        return;
    };
    let mut rig = rig::start(&xiahsc, "xiahsc.db", LONG_HV, h100, LONG_IDS).await;
    let db = rig.db.clone();
    let disa = async |v| put(&db, "T:asyn.DISA", v).await;
    sent_when_taken(
        &mut rig,
        case,
        async || disa("1").await,
        async || disa("0").await,
    )
    .await;
}

#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn an_asyn_record_whose_ioc_is_away_takes_no_calibration_and_no_stop() {
    let Some(case) = rig::case_of_on_ca(&NOT_TAKEN) else {
        return;
    };
    let (mut rig, serial) =
        rig::start_with_serial_ioc(&xiahsc, "xiahsc.db", LONG_HV, h100, LONG_IDS).await;
    sent_when_taken(
        &mut rig,
        case,
        async || serial.go_away().await,
        async || serial.come_back().await,
    )
    .await;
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

/// Answers that a stalled line kept back come in front of the answer to the
/// next question. All of them are read away before the limits are taken.
#[epics_base_rs::epics_test]
async fn the_answers_of_a_long_stall_are_none_to_the_next_questions() {
    let Some(&(of, from, to, by)) = rig::case_of(&[
        ("!", "!H-1 R", "!H-1 R", "itself"),
        ("!", "!H-1 R 2", "!H-1 R", "itself"),
        ("!", "!V-1 R", "!V-1 R", "itself"),
        ("!", "!V-1 R 2", "!V-1 R", "itself"),
        ("!H-1", "!H-1 R", "!H-1 R", "init"),
        ("!V-1", "!V-1 R", "!V-1 R", "init"),
        ("!V-1", "!V-1 R 2", "!V-1 R", "init"),
    ]) else {
        return;
    };
    let setup = |hsc: &Hsc1| {
        unlike_axes(hsc);
        hsc.stall(of, from, to);
    };
    let mut rig = rig::start(&xiahsc, "xiahsc.db", HV, setup, IDS).await;
    rig.expect_missed_reply();
    in_comm_error(&rig).await;
    let n = rig.hsc.seen().len();
    if by == "init" {
        put_hsc(&rig, "init", "1").await;
    }
    let read = || v(&rig, "error") == 0.0;
    let asked = || rig.hsc.seen()[n..].iter().any(|c| c.contains(" R "));
    let missed = || asked() && rig.state() == Some("comm_error");
    assert!(eventually(|| read() || missed()).await);
    rig::run_again_if(!read());
    settled(&rig, &[("error", 0.0)]).await;
    h_axis(&rig, 1.0, 2.0).await;
    v_axis(&rig, 1.5, 0.5).await;
    let limits = [
        ("l.LOPR", -2.0),
        ("l.HOPR", 10.0),
        ("b.LOPR", -1.5),
        ("b.HOPR", 9.0),
    ];
    settled(&rig, &limits).await;
}

/// Answers come later than a read waits, and a client's stop or init has the
/// program ask again before they are there. An outer limit is then no origin:
/// the error would go, and the blades stand 10 mm beside what is shown.
#[epics_base_rs::epics_test]
async fn a_late_outer_limit_is_not_the_origin() {
    let Some(&(id, pv)) = rig::case_of(&[("H-1", "stop"), ("V-1", "stop"), ("H-1", "init")]) else {
        return;
    };
    let setup = |hsc: &Hsc1| {
        unlike_axes(hsc);
        hsc.replies_late_to(&format!("!{id} R 1"), &[1, 1, 0]);
    };
    let mut rig = rig::start(&xiahsc, "xiahsc.db", HV, setup, IDS).await;
    rig.expect_missed_reply();
    in_comm_error(&rig).await;
    put_hsc(&rig, pv, "1").await;
    let read = || v(&rig, "error") == 0.0 && rig.state() != Some("comm_error");
    assert!(eventually(read).await);
    h_axis(&rig, 1.0, 2.0).await;
    v_axis(&rig, 1.5, 0.5).await;
    let limits = [
        ("l.LOPR", -2.0),
        ("l.HOPR", 10.0),
        ("b.LOPR", -1.5),
        ("b.HOPR", 9.0),
    ];
    settled(&rig, &limits).await;
}

/// While neither axis is read the program starts again and again. Only its
/// first start sends the kill, which stops each slit on the line, and one that
/// a client asks for. A start reads stop from the record, and kills once more if
/// the event of that stop comes later.
#[epics_base_rs::epics_test]
async fn a_start_that_is_tried_again_kills_nothing() {
    let Some(&(first, pv, state, kills)) = rig::case_of(&[
        ("written", "", "", 1),
        ("written", "init", "comm_error", 2),
        ("written", "init", "init", 2),
        ("written", "hID", "comm_error", 2),
        ("written", "hOrient", "comm_error", 2),
        ("written", "stop", "comm_error", 2),
        ("written", "stop", "init", 2),
        ("refused", "", "", 1),
        ("refused", "stop", "comm_error", 1),
        // posts a stop of 0, as the start does
        ("refused", "stop.ZSV", "comm_error", 1),
    ]) else {
        return;
    };
    let setup = |hsc: &Hsc1| {
        hsc.set_silent(true);
        if first == "refused" {
            hsc.refuse("!ALL K");
        }
    };
    // Defined before the start, stop does not post the start's own 0.
    let pre = [IDS, &[("T:hsc1:stop", "0")]].concat();
    let mut rig = rig::start(&xiahsc, "xiahsc.db", HV, setup, &pre).await;
    rig.expect_missed_reply();
    assert!(eventually(|| rig.hsc.has_refused()).await);
    in_comm_error(&rig).await;
    let asked = || {
        let seen = rig.hsc.seen();
        seen.iter().filter(|c| c.contains(" R ")).count()
    };
    let mut before = asked();
    if !pv.is_empty() {
        let held = (state == "init").then(|| rig.hold("hBusy"));
        assert!(eventually(|| rig.state() == Some(state)).await);
        put_hsc(&rig, pv, if pv == "hID" { "H-2" } else { "1" }).await;
        drop(held);
        let killed = eventually(|| orders(&rig, 0).len() >= kills).await;
        assert!(killed, "{:?}", rig.hsc.seen());
        assert!(eventually(|| asked() > before).await);
        in_comm_error(&rig).await;
        before = asked();
    }
    if state != "init" {
        assert!(eventually(|| asked() > before).await);
    }
    let seen = rig.hsc.seen();
    let sent = orders(&rig, 0);
    let late = usize::from((pv, state) == ("stop", "init") && sent.len() > kills);
    assert_eq!(sent, vec!["!ALL K"; kills + late], "{seen:?}");
    assert_eq!(seen[0], "!ALL K", "{seen:?}");
}

/// A stop meets a start, and a position is put right behind it. The kill for the
/// event of that stop, too, goes out before the move.
#[epics_base_rs::epics_test]
async fn a_move_put_behind_a_stop_during_a_start_is_not_killed() {
    let Some(&again) = rig::case_of(&[false, true]) else {
        return;
    };
    let setup = |hsc: &Hsc1| {
        h1(hsc);
        hsc.set_silent(again);
    };
    let mut rig = rig::start(&xiahsc, "xiahsc.db", HV, setup, IDS).await;
    if again {
        rig.expect_missed_reply();
        in_comm_error(&rig).await;
        rig.hsc.set_silent(false);
    } else {
        booted(&rig).await;
    }
    let from = rig.hsc.seen().len();
    // In comm_error the program looks at the time when an event comes.
    let start = if again { "debug" } else { "init" };
    if again {
        let later = Duration::from_secs(31);
        general_time::register_current_provider("later", 1, move || Some(WallTime::now() + later));
    }
    rig::put_behind_a_stop(&rig, start, from).await;
    h_axis(&rig, 1.5, 2.0).await;
    quiet().await;
    rig::assert_killed_before_the_move(&orders(&rig, from));
}

/// The network cuts the connection, and the port has not noticed when a stop is
/// written into it, or it is dead for longer. The axis that still moves when it
/// is back is stopped then, and that one alone.
///
/// C defect fixed: C took what was written for sent, and the blades ran on.
#[epics_base_rs::epics_test]
async fn a_stop_on_a_dead_connection_is_sent_again() {
    let Some(&(by, long)) = rig::case_of(&[("stop", false), ("init", false), ("stop", true)])
    else {
        return;
    };
    let mut rig = boot(|hsc| hsc.set("H-1", |m| m.busy_polls = 1_000_000)).await;
    let from = rig.hsc.seen().len();
    put_hsc(&rig, "l", "1.5").await;
    settled(&rig, &[("hBusy", 1.0)]).await;
    assert!(eventually(|| orders(&rig, from).len() == 1).await);
    rig.expect_missed_reply();
    if by == "init" {
        put_hsc(&rig, "init", "1").await;
        assert!(eventually(|| rig.state() == Some("init")).await);
        settled(&rig, &[("init", 0.0)]).await;
    } else {
        let polls = rig.hsc.seen().len();
        assert!(eventually(|| rig.hsc.seen()[polls..].iter().any(|c| c == "!V-1 P")).await);
    }
    if long {
        rig.hsc.lose("!ALL K");
    } else {
        rig.hsc.power_off();
        rig.hsc.power_on();
    }
    if by == "stop" {
        put_hsc(&rig, "stop", "1").await;
        settled(&rig, &[("stop", 0.0)]).await;
    }
    if long {
        assert!(eventually(|| rig.hsc.has_lost()).await);
        rig.hsc.power_off();
        in_comm_error(&rig).await;
        rig.hsc.power_on();
    }
    assert!(eventually(|| rig.hsc.connected()).await);
    let back = Instant::now();
    let stopped = || orders(&rig, from).iter().any(|c| c.ends_with(" K"));
    assert!(eventually(stopped).await, "{:?}", rig.hsc.seen());
    assert!(
        back.elapsed() < Duration::from_secs(15),
        "{:?}",
        back.elapsed()
    );
    settled(&rig, &[("error", 0.0), ("hBusy", 0.0), ("lRB", 1.5)]).await;
    let sent = orders(&rig, from);
    assert_eq!(sent[0], "!H-1 M 1400 1600");
    // The port may have noticed before the stop was written.
    assert!(
        sent[1..] == ["!H-1 K"] || (!long && sent[1..] == ["!ALL K"]),
        "{sent:?}"
    );
}

/// The controller is off when a stop is asked. It is stopped when it is back,
/// wherever the clock was set meanwhile.
#[epics_base_rs::epics_test]
async fn a_stop_is_owed_wherever_the_clock_is_set() {
    if rig::rerun() {
        return;
    }
    let mut rig = boot(|hsc| hsc.set("H-1", |m| m.busy_polls = 1_000_000)).await;
    let from = rig.hsc.seen().len();
    put_hsc(&rig, "l", "1.5").await;
    settled(&rig, &[("hBusy", 1.0)]).await;
    assert!(eventually(|| orders(&rig, from).len() == 1).await);
    rig.expect_missed_reply();
    rig.hsc.power_off();
    in_comm_error(&rig).await;
    put_hsc(&rig, "stop", "1").await;
    settled(&rig, &[("stop", 0.0)]).await;
    let set = Duration::from_secs(3600);
    general_time::register_current_provider("set", 1, move || Some(WallTime::now() + set));
    rig.hsc.power_on();
    assert!(eventually(|| rig.hsc.connected()).await);
    settled(&rig, &[("error", 0.0), ("hBusy", 0.0), ("lRB", 1.5)]).await;
    assert_eq!(orders(&rig, from), ["!H-1 M 1400 1600", "!ALL K"]);
}

/// A move asked after a lost stop is not stopped by it.
#[epics_base_rs::epics_test]
async fn a_move_after_a_lost_stop_goes_on() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|hsc| hsc.set("H-1", |m| m.busy_polls = 8)).await;
    let from = rig.hsc.seen().len();
    put_hsc(&rig, "l", "1.5").await;
    // hBusy is 1 before the move is sent, and a stop put in between drops it.
    assert!(eventually(|| orders(&rig, from).len() == 1).await);
    rig.hsc.lose("!ALL K");
    put_hsc(&rig, "stop", "1").await;
    settled(&rig, &[("stop", 0.0)]).await;
    put_hsc(&rig, "l", "1").await;
    settled(&rig, &[("lRB", 1.0), ("hBusy", 0.0)]).await;
    // The first move's own stop, and none for the second, which runs on for 2 s.
    let sent = orders(&rig, from);
    assert_eq!(sent, ["!H-1 M 1400 1600", "!H-1 K", "!H-1 M 1200 1600"]);
}

/// 30 s is the pause after an ID that is none. An init that follows another at
/// once does not begin it: the blades would run on that long.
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
    let asked = Instant::now();
    assert!(eventually(|| orders(&rig, from).iter().any(|c| c == "!ALL K")).await);
    assert!(
        asked.elapsed() < Duration::from_secs(5),
        "{:?}",
        asked.elapsed()
    );
}

/// A client that asks for the positions over and over does not hold a move back.
#[epics_base_rs::epics_test]
async fn a_client_that_goes_on_locating_does_not_hold_a_move_back() {
    if rig::rerun() {
        return;
    }
    let rig = boot(|_| {}).await;
    let from = rig.hsc.seen().len();
    put_hsc(&rig, "l", "1.5").await;
    let asked = Instant::now();
    while orders(&rig, from).is_empty() {
        assert!(asked.elapsed() < FACT_BUDGET, "no move");
        put_hsc(&rig, "locate", "1").await;
        // not-a-wait: the pace of the client, less than MOVE_HESITATION
        task::sleep(Duration::from_millis(50)).await;
    }
    let after = asked.elapsed();
    assert!(after < Duration::from_secs(5), "{after:?}");
    assert_eq!(orders(&rig, from), ["!H-1 M 1400 1600"]);
}
