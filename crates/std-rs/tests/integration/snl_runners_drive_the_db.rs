//! The compiled `delayDo.st` and `femto.st` programs started on the databases
//! they ship with: `seq` starts the program, the state PVs and the records the
//! program writes are what the cases observe. One case per boundary rather
//! than one per narrative.

#![cfg(tokio_backend)]
// Every case here drives an SNL runner through a real CA server. The
// reactor-free `exec_backend` — selected on a host build by
// `EPICS_RS_BUILD_EXEC_BACKEND=thread`, and unconditionally on RTEMS
// — has no `epics_ca_rs::server::CaServer` to build, so this
// file has no subject there. `[[test]] required-features` cannot name a
// build-script cfg, which is why the gate is here and not in
// `Cargo.toml`.

use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use epics_base_rs::runtime::{general_time, task};
use epics_base_rs::server::recgbl::EventMask;
use epics_base_rs::types::{EpicsValue, WallTime};
use epics_ca_rs::server::{CaServer, CaServerBuilder};
use epics_seq_rs::{SeqThreadId, seq, seq_current_state, seq_stop};
use fact_budget::FACT_BUDGET;
use std_rs::snl::delay_do::delayDo;
use std_rs::snl::femto::femto;

const P: &str = "TEST:";
const R: &str = "dd";

/// [`build_delay_do_ioc`] in the process of its own the test runs again in:
/// seq's `PvSystem` is the process's one (`createOrAttachPvSystem`), on the
/// CA client of the database the first program started on, so a program
/// another test started first would leave this one on that test's records.
/// `None` in the parent, whose test returns.
async fn delay_do_ioc() -> Option<CaServer> {
    if own_process::rerun_with_env::<&str>(&[]) {
        return None;
    }
    Some(build_delay_do_ioc().await)
}

/// Load the shipped template plus a sink for `doSeq`'s first link, so a
/// processed `doSeq` is observable as a value rather than only as a side
/// effect.
async fn build_delay_do_ioc() -> CaServer {
    let template =
        std::fs::read_to_string(format!("{}/delayDo.db", std_rs::STD_DB_DIR)).expect("delayDo.db");
    let db_str = format!("{template}\nrecord(ao, \"TEST:dd:sink\") {{ field(VAL, \"0\") }}\n");
    let macros: HashMap<String, String> = [
        ("P", P),
        ("R", R),
        ("D_LNK1", "TEST:dd:sink PP"),
        ("D_STR1", "7"),
        ("DELAY", "0.15"),
    ]
    .into_iter()
    .map(|(k, v)| (k.to_string(), v.to_string()))
    .collect();

    CaServerBuilder::new()
        .port(0)
        // `sseq` comes from the calc module, not `stdRecords.dbd`, so a .db
        // that names it has to be told where the factory is.
        .register_record_type("sseq", || {
            Box::new(epics_base_rs::server::records::sseq::SseqRecord::default())
        })
        .db_string(&db_str, &macros)
        .unwrap()
        .build()
        .await
        .unwrap()
}

/// Poll until `probe` holds, or give up at [`FACT_BUDGET`]. Returns whether
/// it held: the runner is a task, so every assertion here is about a value
/// arriving, not about a value already being there.
async fn eventually<F>(mut probe: F) -> bool
where
    F: AsyncFnMut() -> bool,
{
    let deadline = task::deadline_from_now(FACT_BUDGET);
    loop {
        if probe().await {
            return true;
        }
        if task::Instant::now() >= deadline {
            return false;
        }
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
}

fn start_delay_do(server: &CaServer) -> SeqThreadId {
    // The sequencer holds a program's first state until the PINI pass is
    // over, which a bare `CaServer` has not run.
    server.database().mark_pini_done();
    seq(&delayDo, &format!("P={P},R={R}"), 0, server.database()).expect("delayDo starts")
}

async fn state_of(server: &CaServer) -> String {
    match server.get(&format!("{P}{R}:state")).await.unwrap() {
        EpicsValue::String(s) => s.to_string(),
        other => panic!("state PV is not a string: {other:?}"),
    }
}

/// Write a field the way a CA client does — which processes the record, so
/// its `monitor()` posts. `CaServer::put` sets the value without processing
/// and the runner would never hear it.
async fn ca_put(server: &CaServer, pv: &str, v: EpicsValue) {
    server
        .database()
        .put_record_field_from_ca(pv, "VAL", v)
        .await
        .unwrap();
}

async fn put_calc(server: &CaServer, leaf: &str, v: f64) {
    ca_put(server, &format!("{P}{R}:{leaf}"), EpicsValue::Double(v)).await;
}

/// `init`'s `when (pvConnectCount() == pvAssignCount())` (`delayDo.st:50`)
/// fires by itself, so a started program lands in `idle` with no input at all
/// — and `{P}{R}:state` says so, which is the whole point of binding it.
#[tokio::test]
async fn a_started_program_publishes_idle_without_being_driven() {
    let Some(server) = delay_do_ioc().await else {
        return;
    };
    let task = start_delay_do(&server);

    assert!(
        eventually(async || state_of(&server).await == "idle").await,
        "state stayed at {:?}",
        state_of(&server).await
    );
    seq_stop(task);
}

/// `idle → standby → maybeWait → idle` with no active event in between
/// (`delayDo.st:101-105`, `:124-129`, `:153-157`). The two transient states are
/// the boundary: `maybeWait` must be passed through in the same evaluation
/// and must never appear on the state PV, because upstream comments its
/// `PVPUTSTR` out (`:127-128`).
#[tokio::test]
async fn standby_that_clears_with_nothing_active_returns_to_idle_via_no_visible_state() {
    let Some(server) = delay_do_ioc().await else {
        return;
    };
    let task = start_delay_do(&server);
    assert!(eventually(async || state_of(&server).await == "idle").await);

    put_calc(&server, "standbyCalc", 1.0).await;
    assert!(
        eventually(async || state_of(&server).await == "standby").await,
        "a raised standby must be published"
    );

    put_calc(&server, "standbyCalc", 0.0).await;
    assert!(
        eventually(async || state_of(&server).await == "idle").await,
        "no active event arrived during standby, so maybeWait must fall to idle"
    );
    assert_ne!(
        state_of(&server).await,
        "maybeWait",
        "maybeWait is never published"
    );
    seq_stop(task);
}

/// The STD-12 case end to end: an `activeCalc` event that lands *while the
/// machine is in `standby`* is tested by no clause there, so it has to survive
/// until `maybeWait` reads it (`delayDo.st:145`). Surviving means the machine
/// waits out DELAY and processes `doSeq` — observable here as the sink taking
/// `STR1`.
#[tokio::test]
async fn an_active_event_during_standby_survives_to_arm_the_wait_and_process_doseq() {
    let Some(server) = delay_do_ioc().await else {
        return;
    };
    let task = start_delay_do(&server);
    assert!(eventually(async || state_of(&server).await == "idle").await);

    put_calc(&server, "standbyCalc", 1.0).await;
    assert!(eventually(async || state_of(&server).await == "standby").await);

    // Raise and drop `active` entirely inside `standby`: only the latched
    // event flag can carry it out.
    put_calc(&server, "activeCalc", 1.0).await;
    put_calc(&server, "activeCalc", 0.0).await;
    tokio::time::sleep(Duration::from_millis(50)).await;
    assert_eq!(
        state_of(&server).await,
        "standby",
        "standby names no active clause, so neither edge may move the machine"
    );

    put_calc(&server, "standbyCalc", 0.0).await;
    assert!(
        eventually(async || state_of(&server).await == "waiting").await,
        "maybeWait must find the latched active event"
    );
    assert!(
        eventually(async || {
            server.get("TEST:dd:sink").await.unwrap() == EpicsValue::Double(7.0)
        })
        .await,
        "the delay must expire on its own and process doSeq"
    );
    assert!(
        eventually(async || state_of(&server).await == "idle").await,
        "action returns to idle"
    );
    seq_stop(task);
}

/// Every monitor queued before an evaluation reaches it. `activeCalc` raised
/// and dropped and `standbyCalc` dropped with nothing yielding between them
/// (the puts complete synchronously on this one-thread runtime) are all
/// queued when the runner next evaluates, so `maybeWait`, entered on the
/// standby drop, finds the active event (`delayDo.st:145`): C's monitor
/// callbacks have raised every flag by then.
#[tokio::test]
async fn monitors_queued_together_all_reach_the_evaluation() {
    let Some(server) = delay_do_ioc().await else {
        return;
    };
    let task = start_delay_do(&server);
    assert!(eventually(async || state_of(&server).await == "idle").await);
    put_calc(&server, "standbyCalc", 1.0).await;
    assert!(eventually(async || state_of(&server).await == "standby").await);

    put_calc(&server, "activeCalc", 1.0).await;
    put_calc(&server, "activeCalc", 0.0).await;
    put_calc(&server, "standbyCalc", 0.0).await;
    assert!(
        eventually(async || state_of(&server).await == "waiting").await,
        "maybeWait must find the active event queued before the standby drop"
    );
    assert!(
        eventually(async || {
            server.get("TEST:dd:sink").await.unwrap() == EpicsValue::Double(7.0)
        })
        .await,
        "the wait must expire and process doSeq"
    );
    seq_stop(task);
}

/// `enable` is the one input whose clause is first in every state that has
/// one. Dropping it parks the machine in `disable` (`:95-99`); raising it
/// crosses `maybeStandby`, which — like `maybeWait` — is never published
/// (`:66-67`).
#[tokio::test]
async fn dropping_enable_parks_in_disable_and_raising_it_crosses_an_unpublished_state() {
    let Some(server) = delay_do_ioc().await else {
        return;
    };
    let task = start_delay_do(&server);
    assert!(eventually(async || state_of(&server).await == "idle").await);

    ca_put(&server, &format!("{P}{R}:enable"), EpicsValue::Short(0)).await;
    assert!(eventually(async || state_of(&server).await == "disable").await);

    ca_put(&server, &format!("{P}{R}:enable"), EpicsValue::Short(1)).await;
    assert!(
        eventually(async || state_of(&server).await == "idle").await,
        "re-enabling falls through maybeStandby to idle"
    );
    assert_ne!(
        state_of(&server).await,
        "maybeStandby",
        "maybeStandby is never published"
    );
    seq_stop(task);
}

/// sequencer R2-2-9 evaluates `delay(delayPeriod)` at every evaluation of the
/// state (`seq_delay`, `seq_if.c`), and `delayPeriod`'s monitor is in the
/// `waiting` event mask. So a `{P}{R}:delay` change after the machine is
/// already `waiting` retimes the wait in flight: raised to 30 s the wait does
/// not finish at 0.15 s, and lowered again below the time already waited it
/// finishes at once. (The hand port armed the delay once on entry; C wins.)
#[tokio::test]
async fn a_delay_change_mid_wait_retimes_the_wait_in_flight() {
    let Some(server) = delay_do_ioc().await else {
        return;
    };
    let task = start_delay_do(&server);
    assert!(eventually(async || state_of(&server).await == "idle").await);

    put_calc(&server, "activeCalc", 1.0).await;
    assert!(eventually(async || state_of(&server).await == "active").await);
    put_calc(&server, "activeCalc", 0.0).await;
    assert!(eventually(async || state_of(&server).await == "waiting").await);

    ca_put(&server, &format!("{P}{R}:delay"), EpicsValue::Double(30.0)).await;
    tokio::time::sleep(Duration::from_millis(600)).await;
    assert_eq!(
        server.get("TEST:dd:sink").await.unwrap(),
        EpicsValue::Double(0.0),
        "the 0.15 s wait was retimed to 30 s, so doSeq must not have run"
    );
    assert_eq!(state_of(&server).await, "waiting");

    ca_put(&server, &format!("{P}{R}:delay"), EpicsValue::Double(0.05)).await;
    assert!(
        eventually(async || {
            server.get("TEST:dd:sink").await.unwrap() == EpicsValue::Double(7.0)
        })
        .await,
        "0.05 s is already past, so the wait ends"
    );
    seq_stop(task);
}

/// `{P}{R}:delay` is a monitor var (`delayDo.st:26`), written as it arrives:
/// a delay posted just before `activeCalc` drops already times the wait the
/// drop arms, though the active event is taken first.
#[tokio::test(flavor = "current_thread")]
async fn a_delay_posted_before_the_active_drop_times_its_wait() {
    let Some(server) = delay_do_ioc().await else {
        return;
    };
    let db = (**server.database()).clone();
    let task = start_delay_do(&server);
    assert!(eventually(async || state_of(&server).await == "idle").await);
    ca_put(&server, &format!("{P}{R}:delay"), EpicsValue::Double(30.0)).await;
    put_calc(&server, "activeCalc", 1.0).await;
    assert!(eventually(async || state_of(&server).await == "active").await);

    // No await between the posts: on this one-thread runtime the runner
    // finds both queued.
    for (leaf, v) in [("delay", 0.05), ("activeCalc", 0.0)] {
        let rec = db.get_record(format!("{P}{R}:{leaf}")).unwrap();
        let mut inst = rec.write();
        inst.record.put_field("VAL", EpicsValue::Double(v)).unwrap();
        inst.notify_field("VAL", EventMask::VALUE | EventMask::LOG);
    }
    assert!(
        eventually(async || {
            server.get("TEST:dd:sink").await.unwrap() == EpicsValue::Double(7.0)
        })
        .await,
        "the wait must be the 0.05 s delay, not the 30 s one"
    );
    seq_stop(task);
}

/// C sits in `init` forever when an assigned PV never connects
/// (`pvConnectCount() == pvAssignCount()`, `delayDo.st:50`), so nothing is
/// ever published to `{P}{R}:state`, which keeps `delayDo.db`'s "init". The hand port returned an error here;
/// the compiled program does what C does.
#[tokio::test]
async fn a_program_whose_pvs_are_absent_stays_in_init() {
    let Some(server) = delay_do_ioc().await else {
        return;
    };
    server.database().mark_pini_done();
    let tid = seq(&delayDo, "P=NOSUCH:,R=dd", 0, server.database()).expect("seq starts");

    tokio::time::sleep(Duration::from_millis(500)).await;
    assert_eq!(
        state_of(&server).await,
        "init",
        "init never completes, so the record keeps delayDo.db's VAL"
    );
    seq_stop(tid);
}

/// STD-12 boundary 2: the flag `active` consumes (`delayDo.st:175`) does not
/// survive into the next standby cycle, so a standby with no `active` traffic
/// returns to idle without a second `doSeq`.
#[tokio::test]
async fn the_active_flag_does_not_survive_into_the_next_standby_cycle() {
    let Some(server) = delay_do_ioc().await else {
        return;
    };
    let task = start_delay_do(&server);
    assert!(eventually(async || state_of(&server).await == "idle").await);

    put_calc(&server, "standbyCalc", 1.0).await;
    assert!(eventually(async || state_of(&server).await == "standby").await);
    put_calc(&server, "activeCalc", 1.0).await;
    put_calc(&server, "standbyCalc", 0.0).await;
    assert!(eventually(async || state_of(&server).await == "active").await);
    put_calc(&server, "activeCalc", 0.0).await;
    assert!(
        eventually(async || {
            server.get("TEST:dd:sink").await.unwrap() == EpicsValue::Double(7.0)
        })
        .await
    );
    assert!(eventually(async || state_of(&server).await == "idle").await);

    server
        .put("TEST:dd:sink", EpicsValue::Double(0.0))
        .await
        .unwrap();
    put_calc(&server, "standbyCalc", 1.0).await;
    assert!(eventually(async || state_of(&server).await == "standby").await);
    put_calc(&server, "standbyCalc", 0.0).await;
    assert!(eventually(async || state_of(&server).await == "idle").await);
    tokio::time::sleep(Duration::from_millis(400)).await;
    assert_eq!(
        server.get("TEST:dd:sink").await.unwrap(),
        EpicsValue::Double(0.0),
        "no active event in this cycle, so doSeq must not run"
    );
    seq_stop(task);
}

/// `standby` during `waiting` resumes the wait afterwards; a wait that
/// `disable` ends is over, so a later standby with no activity runs nothing.
#[tokio::test]
async fn a_disabled_wait_is_not_resumed_after_a_later_standby() {
    let Some(server) = delay_do_ioc().await else {
        return;
    };
    let task = start_delay_do(&server);
    let reaches = async |state: &str| {
        assert!(
            eventually(async || state_of(&server).await == state).await,
            "{:?}, want {state}",
            state_of(&server).await
        );
    };
    let enable = format!("{P}{R}:enable");
    reaches("idle").await;
    for activity in [false, true] {
        ca_put(&server, &format!("{P}{R}:delay"), EpicsValue::Double(2.0)).await;
        put_calc(&server, "activeCalc", 1.0).await;
        reaches("active").await;
        put_calc(&server, "activeCalc", 0.0).await;
        reaches("waiting").await;
        put_calc(&server, "standbyCalc", 1.0).await;
        reaches("standby").await;
        put_calc(&server, "standbyCalc", 0.0).await;
        reaches("waiting").await;
        if activity {
            put_calc(&server, "activeCalc", 1.0).await;
            reaches("active").await;
        }
        ca_put(&server, &enable, EpicsValue::Enum(0)).await;
        reaches("disable").await;
        put_calc(&server, "activeCalc", 0.0).await;
        ca_put(&server, &format!("{P}{R}:delay"), EpicsValue::Double(0.0)).await;
        ca_put(&server, &enable, EpicsValue::Enum(1)).await;
        reaches("idle").await;
        put_calc(&server, "standbyCalc", 1.0).await;
        reaches("standby").await;
        put_calc(&server, "standbyCalc", 0.0).await;
        // `action` puts doSeq, SYNC, before it shows "idle".
        reaches("idle").await;
        assert_eq!(
            server.get("TEST:dd:sink").await.unwrap(),
            EpicsValue::Double(0.0),
            "activity {activity}"
        );
    }
    seq_stop(task);
}

/// `DEBUG_PRINT_HEADER` prints `SNLtaskName` with `%s`; delayDo.st leaves it
/// unset in C, so `init` now assigns it. The program prints on stdout, so the
/// case re-runs itself as a child process and reads the line from there.
#[tokio::test]
async fn rv7_delaydo_debug_names_the_program() {
    if !own_process::is_child() {
        let out = own_process::Child::of_this_test().output();
        assert!(
            out.status.success(),
            "{}",
            String::from_utf8_lossy(&out.stderr)
        );
        let stdout = String::from_utf8(out.stdout).unwrap();
        let line = stdout
            .lines()
            .find(|l| l.ends_with("idle -> standby"))
            .unwrap_or_else(|| panic!("no idle -> standby line in {stdout}"));
        assert!(line.contains(",delayDo,3> "), "{line}");
        return;
    }
    let server = build_delay_do_ioc().await;
    server
        .put(&format!("{P}{R}:debug"), EpicsValue::Long(3))
        .await
        .unwrap();
    let task = start_delay_do(&server);
    assert!(eventually(async || state_of(&server).await == "idle").await);
    put_calc(&server, "standbyCalc", 1.0).await;
    assert!(eventually(async || state_of(&server).await == "standby").await);
    seq_stop(task);
}

// ---------------------------------------------------------------------------
// femto
// ---------------------------------------------------------------------------

/// `femto.st` assigns its four gain-bit PVs by whole name, so the test owns
/// them; `{P}{H}{F}` composes the rest, as `femto.db` names them.
async fn femto_ioc() -> Option<CaServer> {
    femto_ioc_with_bits([0; 4]).await
}

/// The same, with the four bit PVs (`bit0`, `bit1`, `bit2`, `noise`) loaded at
/// `bits`, so `init` reads them; in a process of its own as
/// [`delay_do_ioc`] is.
async fn femto_ioc_with_bits(bits: [i32; 4]) -> Option<CaServer> {
    femto_ioc_with_bits_taking(bits, "0").await
}

/// The same, with a put of a bit PV completing `delay` seconds later, as an
/// amplifier's own IOC may take.
async fn femto_ioc_with_bits_taking(bits: [i32; 4], delay: &str) -> Option<CaServer> {
    femto_ioc_with(bits, delay, "").await
}

/// "linger" holds, or has held, the records of its chain.
static HELD: AtomicBool = AtomicBool::new(false);

async fn femto_ioc_with(bits: [i32; 4], delay: &str, extra: &str) -> Option<CaServer> {
    if own_process::rerun_with_env::<&str>(&[]) {
        return None;
    }
    let template =
        std::fs::read_to_string(format!("{}/femto.db", std_rs::STD_DB_DIR)).expect("femto.db");
    let mut db_str = template;
    for (bit, v) in ["bit0", "bit1", "bit2", "noise"].iter().zip(bits) {
        let flnk = if delay == "0" { "" } else { "TEST:fem:slow" };
        db_str += &format!(
            "\nrecord(longout, \"TEST:fem:{bit}\") {{ field(VAL, \"{v}\") field(FLNK, \"{flnk}\") }}"
        );
    }
    db_str += &format!(
        "\nrecord(ao, \"TEST:fem:done\") {{ }}\n\
         record(seq, \"TEST:fem:slow\") {{ field(DLY1, \"{delay}\") field(DOL1, \"1\") field(LNK1, \"TEST:fem:done\") }}\n{extra}"
    );
    let macros: HashMap<String, String> = [("P", "TEST:"), ("H", "fem"), ("F", "01")]
        .into_iter()
        .map(|(k, v)| (k.to_string(), v.to_string()))
        .collect();

    let server = CaServerBuilder::new()
        .port(0)
        .register_subroutine("linger", |_| {
            HELD.store(true, Ordering::Release);
            // not-a-wait: the records of the chain, held while the program hears of the put
            std::thread::sleep(Duration::from_millis(200));
            Ok(0)
        })
        .db_string(&db_str, &macros)
        .unwrap()
        .build()
        .await
        .unwrap();
    Some(server)
}

/// [`femto_ioc_with_bits`] at index 8, the noise bit alone, with each bit and
/// `gainidx` processed once, for a case that puts `gainidx`: the startup then
/// writes only what they hold and posts nothing. A record loaded with VAL is
/// still undefined, so its first processing posts.
async fn femto_ioc_holding_index_8() -> Option<CaServer> {
    let server = femto_ioc_with_bits([0, 0, 0, 1]).await?;
    for (bit, v) in [("bit0", 0), ("bit1", 0), ("bit2", 0), ("noise", 1)] {
        ca_put(&server, &format!("TEST:fem:{bit}"), EpicsValue::Long(v)).await;
    }
    ca_put(&server, "TEST:fem01gainidx", EpicsValue::Short(8)).await;
    Some(server)
}

/// Starts the program and returns once it is in `idle`, the one state with a
/// clause for a bit or `gainidx` event. `init` publishes `gain` before it
/// clears every flag, so a put made once `gain` reads can be cleared before
/// the program waits for it.
async fn start_femto(server: &CaServer) -> SeqThreadId {
    server.database().mark_pini_done();
    let macros =
        "P=TEST:,H=fem,F=01,G1=TEST:fem:bit0,G2=TEST:fem:bit1,G3=TEST:fem:bit2,NO=TEST:fem:noise";
    let task = seq(&femto, macros, 0, server.database()).expect("femto starts");
    assert!(
        eventually(async || seq_current_state(task) == Some("idle")).await,
        "femto is in {:?}",
        seq_current_state(task)
    );
    task
}

/// `init` reads the bits, finds them all clear, and takes the documented
/// default of index 8 = 1e3 (`femto.st:69-74`), publishing `gainidx` and
/// `gain` before anything drives it.
#[tokio::test]
async fn femto_init_publishes_the_all_bits_off_default() {
    let Some(server) = femto_ioc().await else {
        return;
    };
    let task = start_femto(&server).await;

    assert!(
        eventually(async || {
            server.get("TEST:fem01gain").await.unwrap() == EpicsValue::Double(1e3)
        })
        .await,
        "gain stayed at {:?}",
        server.get("TEST:fem01gain").await.unwrap()
    );
    seq_stop(task);
}

/// A `gainidx` put takes `changeGain`'s applying arm, which is the only arm
/// that drives the amplifier's bit PVs (`femto.st:196-336`). Index 3 is
/// `t0=1, t1=1, t2=0, tx=0`.
#[tokio::test]
async fn femto_gain_index_put_drives_the_bit_pvs() {
    let Some(server) = femto_ioc_holding_index_8().await else {
        return;
    };
    let task = start_femto(&server).await;

    ca_put(&server, "TEST:fem01gainidx", EpicsValue::Short(3)).await;

    assert!(
        eventually(async || {
            server.get("TEST:fem:bit0").await.unwrap() == EpicsValue::Long(1)
                && server.get("TEST:fem:bit1").await.unwrap() == EpicsValue::Long(1)
                && server.get("TEST:fem:bit2").await.unwrap() == EpicsValue::Long(0)
                && server.get("TEST:fem:noise").await.unwrap() == EpicsValue::Long(0)
        })
        .await,
        "bits are {:?} {:?} {:?} {:?}",
        server.get("TEST:fem:bit0").await.unwrap(),
        server.get("TEST:fem:bit1").await.unwrap(),
        server.get("TEST:fem:bit2").await.unwrap(),
        server.get("TEST:fem:noise").await.unwrap()
    );
    assert!(
        eventually(async || {
            server.get("TEST:fem01gain").await.unwrap() == EpicsValue::Double(1e8)
        })
        .await,
        "index 3 is 10^8"
    );
    seq_stop(task);
}

/// A bit PV moved by something other than the program takes `updateGain`,
/// which recomputes the index from all four bits and publishes it
/// (`femto.st:120-148`) without driving the bits back.
#[tokio::test]
async fn femto_external_bit_change_recomputes_the_index() {
    let Some(server) = femto_ioc().await else {
        return;
    };
    let task = start_femto(&server).await;

    // `init` applied index 8, which leaves the noise bit set. Raising t2 on
    // top of it is index 12 = `(tx << 3) | (t2 << 2)`, gain 1e7 — the index
    // comes from all four bits, not from the one that moved.
    ca_put(&server, "TEST:fem:bit2", EpicsValue::Long(1)).await;

    assert!(
        eventually(async || {
            server.get("TEST:fem01gainidx").await.unwrap() == EpicsValue::Enum(12)
        })
        .await,
        "gainidx is {:?}",
        server.get("TEST:fem01gainidx").await.unwrap()
    );
    assert!(
        eventually(async || {
            server.get("TEST:fem01gain").await.unwrap() == EpicsValue::Double(1e7)
        })
        .await,
        "gain is {:?}",
        server.get("TEST:fem01gain").await.unwrap()
    );
    seq_stop(task);
}

/// A bit PV outside {0,1} takes the invalid-gain fallback (index 6, 1e11)
/// instead of C's unchecked shift, whose negative result indexed `powers[]`.
#[tokio::test]
async fn femto_out_of_range_bit_falls_back_to_the_invalid_gain() {
    let Some(server) = femto_ioc().await else {
        return;
    };
    let task = start_femto(&server).await;

    ca_put(&server, "TEST:fem:bit0", EpicsValue::Long(-1)).await;

    assert!(
        eventually(async || {
            server.get("TEST:fem01gain").await.unwrap() == EpicsValue::Double(1e11)
        })
        .await,
        "gain is {:?}",
        server.get("TEST:fem01gain").await.unwrap()
    );
    seq_stop(task);
}

/// Two bits raised back to back end on the index of both. An intermediate
/// index from `bit0` alone is not ruled out: C's CAC-event delivers `bit0`
/// within microseconds, `updateGain` reads `t1` about 55 µs later
/// (`femto.st:123`), and two CA puts land 100-160 µs apart, so C normally
/// publishes 9 and then 11.
#[tokio::test]
async fn femto_bits_raised_back_to_back_end_on_the_index_of_both() {
    let Some(server) = femto_ioc().await else {
        return;
    };
    let task = start_femto(&server).await;

    // `init` applied index 8, the noise bit alone; bit0 and bit1 on top of
    // it are index 11, 1e6 (`femto.st:52`).
    ca_put(&server, "TEST:fem:bit0", EpicsValue::Long(1)).await;
    ca_put(&server, "TEST:fem:bit1", EpicsValue::Long(1)).await;
    assert!(
        eventually(async || {
            server.get("TEST:fem01gainidx").await.unwrap() == EpicsValue::Enum(11)
        })
        .await,
        "gainidx is {:?}",
        server.get("TEST:fem01gainidx").await.unwrap()
    );
    assert!(
        eventually(async || {
            server.get("TEST:fem01gain").await.unwrap() == EpicsValue::Double(1e6)
        })
        .await,
        "gain is {:?}",
        server.get("TEST:fem01gain").await.unwrap()
    );
    seq_stop(task);
}

/// C computes `(tx << 3) | (t2 << 2) | (t1 << 1) | t0` on whatever the bit PVs
/// hold, so a bit of 2 on top of `tx` is index 10 (1e5). Only a bit that would
/// make the shift undefined or overflow the index range is refused.
#[tokio::test]
async fn femto_a_bit_of_two_keeps_c_s_arithmetic() {
    let Some(server) = femto_ioc().await else {
        return;
    };
    let task = start_femto(&server).await;

    // `init` left the noise bit set; t0 = 2 is then index 8 | 2 = 10.
    ca_put(&server, "TEST:fem:bit0", EpicsValue::Long(2)).await;

    assert!(
        eventually(async || {
            server.get("TEST:fem01gain").await.unwrap() == EpicsValue::Double(1e5)
                && server.get("TEST:fem01gainidx").await.unwrap() == EpicsValue::Enum(10)
        })
        .await,
        "gain is {:?}",
        server.get("TEST:fem01gain").await.unwrap()
    );
    seq_stop(task);
}

/// `init` with t0 = 1 and t1 = -1: the bits sum to zero, so C takes the
/// all-bits-off default (index 8, 1e3) without shifting a negative value.
#[tokio::test]
async fn femto_init_bits_summing_to_zero_take_the_default() {
    let Some(server) = femto_ioc_with_bits([1, -1, 0, 0]).await else {
        return;
    };
    let task = start_femto(&server).await;

    assert!(
        eventually(async || {
            server.get("TEST:fem01gainidx").await.unwrap() == EpicsValue::Enum(8)
                && server.get("TEST:fem01gain").await.unwrap() == EpicsValue::Double(1e3)
        })
        .await,
        "gain is {:?}",
        server.get("TEST:fem01gain").await.unwrap()
    );
    seq_stop(task);
}

/// femto runs without `+s`, so a monitor can rewrite `gainidx` or a bit PV
/// while a clause is between checking it and indexing `powers[]` with it. The
/// puts below land inside the apply arm's blocking `PVPUT`s; a program that
/// indexed `powers` with the re-read value panics its state-set thread on 99
/// and then no later put takes effect.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn femto_gainidx_put_between_check_and_use_leaves_the_program_running() {
    let Some(server) = femto_ioc_holding_index_8().await else {
        return;
    };
    let task = start_femto(&server).await;
    ca_put(&server, "TEST:fem01gainidx", EpicsValue::Short(3)).await;
    tokio::time::sleep(Duration::from_millis(10)).await;
    ca_put(&server, "TEST:fem01gainidx", EpicsValue::Short(99)).await;
    tokio::time::sleep(Duration::from_millis(300)).await;
    let i = server.get("TEST:fem01gainidx").await.unwrap();
    ca_put(&server, "TEST:fem01gainidx", EpicsValue::Short(4)).await;
    let alive =
        eventually(async || server.get("TEST:fem01gain").await.unwrap() == EpicsValue::Double(1e9))
            .await;
    let g = server.get("TEST:fem01gain").await.unwrap();
    seq_stop(task);
    assert!(alive, "program dead, gain {g:?} gainidx after 99 {i:?}");
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn femto_bit_put_between_read_and_use_leaves_the_program_running() {
    let Some(server) = femto_ioc().await else {
        return;
    };
    let task = start_femto(&server).await;
    ca_put(&server, "TEST:fem:bit0", EpicsValue::Long(1)).await;
    tokio::time::sleep(Duration::from_millis(10)).await;
    ca_put(&server, "TEST:fem:bit0", EpicsValue::Long(-1)).await;
    tokio::time::sleep(Duration::from_millis(300)).await;
    ca_put(&server, "TEST:fem01gainidx", EpicsValue::Short(4)).await;
    let alive =
        eventually(async || server.get("TEST:fem01gain").await.unwrap() == EpicsValue::Double(1e9))
            .await;
    let g = server.get("TEST:fem01gain").await.unwrap();
    seq_stop(task);
    assert!(alive, "program dead, gain {g:?}");
}

/// The program ends on index `req`, in the record, the gain and the bits.
async fn femto_ends_on(server: &CaServer, req: i16, what: &str) {
    let bits: Vec<_> = (0..4)
        .map(|n| EpicsValue::Long(i32::from(req >> n & 1)))
        .collect();
    let power = if req < 8 { req + 5 } else { req - 5 };
    let gain = EpicsValue::Double(10f64.powi(i32::from(power)));
    let read = async || {
        let mut now = Vec::new();
        for pv in ["bit0", "bit1", "bit2", "noise"] {
            now.push(server.get(&format!("TEST:fem:{pv}")).await.unwrap());
        }
        (
            server.get("TEST:fem01gainidx").await.unwrap(),
            server.get("TEST:fem01gain").await.unwrap(),
            now,
        )
    };
    let want = (EpicsValue::Enum(req as u16), gain, bits);
    assert!(
        eventually(async || read().await == want).await,
        "{what}: {:?}, want {want:?}",
        read().await
    );
}

async fn the_later_request_holds(server: &CaServer, first: i16, second: i16, gap: Duration) {
    ca_put(server, "TEST:fem01gainidx", EpicsValue::Short(first)).await;
    // not-a-wait: the second request comes `gap` into the first one's work.
    tokio::time::sleep(gap).await;
    ca_put(server, "TEST:fem01gainidx", EpicsValue::Short(second)).await;
    femto_ends_on(server, second, &format!("{first}, {second} after {gap:?}")).await;
}

/// A gain asked for while the bits of the one before are being written is
/// the next one applied.
#[tokio::test]
async fn femto_takes_a_request_made_while_it_writes_the_bits() {
    let Some(server) = femto_ioc_with_bits_taking([0, 0, 0, 1], "0.1").await else {
        return;
    };
    let task = start_femto(&server).await;
    for (first, second) in [(3, 5), (5, 3)] {
        the_later_request_holds(&server, first, second, Duration::from_millis(150)).await;
    }
    seq_stop(task);
}

/// A bit changed from outside in that time is what the amplifier holds, so
/// the index and the gain follow it; a request made as well goes first.
#[tokio::test]
async fn femto_follows_a_bit_changed_while_it_writes_the_bits() {
    let Some(server) = femto_ioc_with_bits_taking([0, 0, 0, 1], "0.1").await else {
        return;
    };
    let task = start_femto(&server).await;
    let writes_bit2 = async |v: i32| {
        assert!(
            eventually(async || server.get("TEST:fem:bit2").await.unwrap() == EpicsValue::Long(v))
                .await
        );
    };
    ca_put(&server, "TEST:fem01gainidx", EpicsValue::Short(5)).await;
    writes_bit2(1).await;
    ca_put(&server, "TEST:fem:bit0", EpicsValue::Long(0)).await;
    femto_ends_on(&server, 4, "bit 0 off while 5 is written").await;

    ca_put(&server, "TEST:fem01gainidx", EpicsValue::Short(3)).await;
    writes_bit2(0).await;
    ca_put(&server, "TEST:fem01gainidx", EpicsValue::Short(6)).await;
    ca_put(&server, "TEST:fem:bit0", EpicsValue::Long(0)).await;
    femto_ends_on(&server, 6, "bit 0 off and 6 asked for while 3 is written").await;
    seq_stop(task);
}

/// Bits written at once: the request comes with the bits' own monitors, which
/// must not put the index before it back.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn femto_keeps_a_request_that_comes_with_its_own_bits() {
    let Some(server) = femto_ioc().await else {
        return;
    };
    let task = start_femto(&server).await;
    for step in 0..40 {
        let gap = Duration::from_micros(50 * step);
        the_later_request_holds(&server, 3, 5, gap).await;
        the_later_request_holds(&server, 5, 3, gap).await;
    }
    seq_stop(task);
}

/// 5 asked for while the start puts `gain`, after the index of the bits.
#[tokio::test]
async fn femto_takes_a_request_made_during_the_start() {
    let chain = r#"
record(ao, "TEST:fem01gain") { field(FLNK, "TEST:fem:hold") }
record(sub, "TEST:fem:hold") { field(SNAM, "linger") }
"#;
    let Some(server) = femto_ioc_with([0, 0, 0, 1], "0", chain).await else {
        return;
    };
    let ask = async {
        assert!(eventually(async || HELD.load(Ordering::Acquire)).await);
        ca_put(&server, "TEST:fem01gainidx", EpicsValue::Short(5)).await;
    };
    let (task, ()) = tokio::join!(start_femto(&server), ask);
    femto_ends_on(&server, 5, "5 asked for during the start").await;
    seq_stop(task);
}

/// A put of `TEST:fem:hand` sets `bit2` and 200 ms later puts `req` to
/// `gainidx`, which is locked for all that time: what the program puts there
/// meanwhile comes right after `req`. The program ends on `idx`.
async fn a_bit_from_outside_and_then(req: i16, idx: i16) {
    let chain = format!(
        r#"
record(longout, "TEST:fem:hand") {{ field(OUT, "TEST:fem:bit2 PP") field(FLNK, "TEST:fem:hold") }}
record(sub, "TEST:fem:hold") {{ field(SNAM, "linger") field(FLNK, "TEST:fem:user") }}
record(calcout, "TEST:fem:user") {{ field(CALC, "{req}") field(OUT, "TEST:fem01gainidx PP") }}
"#
    );
    let Some(server) = femto_ioc_with([0, 0, 0, 1], "0", &chain).await else {
        return;
    };
    let task = start_femto(&server).await;
    femto_ends_on(&server, 8, "the start").await;
    ca_put(&server, "TEST:fem:hand", EpicsValue::Long(1)).await;
    femto_ends_on(&server, idx, &format!("{req} asked for after bit2")).await;
    seq_stop(task);
}

#[tokio::test]
async fn femto_a_bit_from_outside_takes_no_request_back() {
    a_bit_from_outside_and_then(5, 5).await;
}

/// The index asked for is the one that stands: its put posts nothing, and the
/// bit is followed.
#[tokio::test]
async fn femto_a_bit_from_outside_is_followed_beside_the_index_that_stands() {
    a_bit_from_outside_and_then(8, 12).await;
}

/// A bit changed from outside is shown and a gain asked for after it is taken,
/// also behind a put of the index that stands. The clock of the bits' IOC is
/// ours, 5 s behind it and 5 s ahead.
#[tokio::test]
async fn femto_a_bit_is_followed_whatever_its_clock_says() {
    let Some(server) = femto_ioc_holding_index_8().await else {
        return;
    };
    general_time::register_event_provider("other IOCs", 50, |event| match event {
        7 => Some(WallTime::now().saturating_sub(Duration::from_secs(5))),
        // not-a-wait: a clock that is ahead
        8 => Some(WallTime::now() + Duration::from_secs(5)),
        _ => None,
    });
    let task = start_femto(&server).await;
    femto_ends_on(&server, 8, "the start").await;
    for tse in [0, 7, 8] {
        for bit in ["bit0", "bit1", "bit2", "noise"] {
            server
                .database()
                .put_record_field_from_ca(&format!("TEST:fem:{bit}"), "TSE", EpicsValue::Short(tse))
                .await
                .unwrap();
        }
        for (idx, bit2, shown) in [(5, 0, 1), (8, 1, 12), (12, 0, 8)] {
            ca_put(&server, "TEST:fem01gainidx", EpicsValue::Short(idx)).await;
            femto_ends_on(&server, idx, &format!("TSE {tse}, asked for {idx}")).await;
            ca_put(&server, "TEST:fem:bit2", EpicsValue::Long(bit2)).await;
            femto_ends_on(&server, shown, &format!("TSE {tse}, bit2 = {bit2}")).await;
        }
    }
    seq_stop(task);
}

/// `gainidx` refuses the index of a bit set from outside, and takes the next.
#[tokio::test]
async fn femto_shows_the_index_after_one_that_was_refused() {
    let Some(server) = femto_ioc_holding_index_8().await else {
        return;
    };
    let task = start_femto(&server).await;
    femto_ends_on(&server, 8, "the start").await;
    let disable = async |on: u8| {
        server
            .database()
            .put_record_field_from_ca("TEST:fem01gainidx", "DISP", EpicsValue::UChar(on))
            .await
            .unwrap()
    };
    disable(1).await;
    ca_put(&server, "TEST:fem:bit0", EpicsValue::Long(1)).await;
    let gain = EpicsValue::Double(1e4);
    assert!(eventually(async || server.get("TEST:fem01gain").await.unwrap() == gain).await);
    disable(0).await;
    ca_put(&server, "TEST:fem:bit1", EpicsValue::Long(1)).await;
    femto_ends_on(&server, 11, "bit1 after the refusal").await;
    seq_stop(task);
}

/// The request comes some 10 us later each round, so in one of them between
/// the program's look at the 99 and its put of the index it goes back to.
#[tokio::test]
async fn femto_a_refused_index_takes_no_request_back() {
    let Some(server) = femto_ioc_holding_index_8().await else {
        return;
    };
    let task = start_femto(&server).await;
    for step in 0..60 {
        let (req, gap) = ([5, 3][step % 2], Duration::from_micros(10 * step as u64));
        ca_put(&server, "TEST:fem01gainidx", EpicsValue::Short(99)).await;
        let refused = Instant::now();
        while refused.elapsed() < gap {
            std::hint::spin_loop();
        }
        ca_put(&server, "TEST:fem01gainidx", EpicsValue::Short(req)).await;
        femto_ends_on(&server, req, &format!("{req}, {gap:?} after 99")).await;
    }
    seq_stop(task);
}

/// The value `gainidx` has when the program starts is no request, also where
/// the record refuses the index the program puts for the bits.
#[tokio::test]
async fn femto_start_leaves_the_bits_beside_an_index_that_refuses() {
    let extra = r#"record(mbbo, "TEST:fem01gainidx") { field(VAL, "5") field(PINI, "YES") field(DISP, "1") }"#;
    let Some(server) = femto_ioc_with([0, 0, 0, 1], "0", extra).await else {
        return;
    };
    let task = start_femto(&server).await;
    ca_put(&server, "TEST:fem:bit0", EpicsValue::Long(1)).await;
    let gain = EpicsValue::Double(1e4);
    assert!(
        eventually(async || server.get("TEST:fem01gain").await.unwrap() == gain).await,
        "gain {:?}",
        server.get("TEST:fem01gain").await
    );
    let noise = server.get("TEST:fem:noise").await.unwrap();
    assert_eq!(noise, EpicsValue::Long(1));
    seq_stop(task);
}
