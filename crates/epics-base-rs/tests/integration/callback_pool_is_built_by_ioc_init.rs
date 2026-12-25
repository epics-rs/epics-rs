//! **The sizes of the callback bands and of the `scanOnce` ring MUST NOT be
//! fixed before the `iocInit` line performs the build**, whatever a driver
//! has waited for or spawned by then.
//!
//! C builds the pool in exactly one place — `iocState = iocBuilding; taskwdInit();
//! callbackInit();` inside `iocBuild_1` (`iocInit.c:148-152`) — and that
//! position is the whole contract of `callbackSetQueueSize` and
//! `callbackParallelThreads`: `callbackInit` reads their knobs once, so both
//! refuse afterwards (`callback.c:106-109`, `:162-165`)
//! and their usage strings say "Must be called before iocInit()".
//!
//! GROUND TRUTH — the built C `softIoc` (7.0.10.1-DEV) and `softioc-rs` on the
//! same `st.cmd`, `callbackSetQueueSize 5000` / `dbLoadRecords` / `iocInit` /
//! `callbackQueueShow 0` / `callbackSetQueueSize 6000`:
//!
//! ```text
//! C:    (line 1 silent)              Q SIZE 5000   then "Callback system already initialized"
//! port: "Callback system already     Q SIZE 2000   then "Callback system already initialized"
//!        initialized"
//! ```
//!
//! Under `on error break` the port's refusal on line 1 broke the boot where C
//! ran on. Two things built the pool before the script: the explicit
//! `background_init()` at the top of `IocApplication::run_to_completion`, and
//! — the reason moving that alone changed nothing — the ASG `INP*` watcher and
//! the HAG DNS refresher, both of which `spawn_background`, and both of which
//! were started with the ACF cell before the script. A motor's or a Modbus
//! port's poll timer did the same from a script line of its own.
//!
//! This file pins the invariant from the shell's side, which is where it is
//! observable: the state of the pool on the line before `iocInit` and on the
//! line after it.

use std::sync::{Arc, Mutex};

use epics_base_rs::server::ioc_app::IocApplication;
use epics_base_rs::server::iocsh::registry::{ArgValue, CommandDef, CommandOutcome};

/// What the pool looks like from a startup-script line: whether it is sized
/// (the predicate `callbackSetQueueSize` refuses on, C's
/// `epicsAtomicGetIntT(&cbState) != cbInit`) and, if it is, the bands' queue
/// depth and the `scanOnce` ring's.
type PoolProbe = (bool, Option<usize>, Option<usize>);

fn probe(into: Arc<Mutex<Vec<PoolProbe>>>) -> CommandDef {
    CommandDef::new(
        "probeCallbackPool",
        vec![],
        "probeCallbackPool - record the callback pool's state for this test",
        move |_args: &[ArgValue], _ctx: &_| {
            let started = epics_base_rs::runtime::task::background_started();
            let size = epics_base_rs::runtime::task::background_callback_stats(false)
                .map(|bands| bands[0].size);
            let once = epics_base_rs::runtime::task::background_scan_once_stats(false)
                .map(|ring| ring.size);
            into.lock().unwrap().push((started, size, once));
            Ok(CommandOutcome::Continue)
        },
    )
}

/// A real `st.cmd` on disk: `on error break` is a script directive, and a
/// refused line has to reach the shell as a script line for it to act on.
fn st_cmd(name: &str, lines: &[&str]) -> String {
    let path = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join(name);
    std::fs::write(&path, format!("{}\n", lines.join("\n"))).expect("write st.cmd");
    path.to_string_lossy().into_owned()
}

/// Both halves of the contract in one boot, because they are one rule seen
/// from either side of the `iocInit` line.
///
/// The last two lines are the refusal's proof: under `on error break` C stops
/// the script on a `callbackSetQueueSize` after `iocInit` — measured,
/// `Callback system already initialized` / `iocsh Error: Break` / `ERROR:
/// Error in brk2.cmd`, with the following line never run — so line 7 must
/// break the script and the `probeCallbackPool` on line 8 must not record a
/// third entry.
#[epics_macros_rs::epics_test]
async fn the_script_owns_the_queue_size_until_ioc_init_builds_the_pool() {
    use epics_base_rs::runtime::background::CallbackPriority;
    use epics_base_rs::runtime::task::{sleep_background, spawn_background};
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    // What a driver configured above the size lines leaves running.
    spawn_background(CallbackPriority::Low, async {
        // not-a-wait: the timer's use before `iocInit` is what is under test
        sleep_background(std::time::Duration::from_millis(1)).await
    })
    .await
    .expect("a timer wait before `iocInit`");
    let seen = Arc::new(Mutex::new(Vec::new()));
    let script = st_cmd(
        "callback_pool.cmd",
        &[
            "on error break",
            "probeCallbackPool",
            "callbackSetQueueSize 5000",
            "scanOnceSetQueueSize 5001",
            "iocInit",
            "probeCallbackPool",
            "callbackSetQueueSize 6000",
            "probeCallbackPool",
        ],
    );
    let failure = IocApplication::new()
        .port(0)
        .register_startup_command(probe(seen.clone()))
        .startup_script(&script)
        .run(|_config| async move { Ok(()) })
        .await
        .expect_err("`on error break` on a refused line ends the script");
    assert!(
        failure.to_string().ends_with(":7"),
        "line 7 is the `callbackSetQueueSize` after `iocInit`, and it is the \
         line that must break the script: {failure}"
    );

    let seen = seen.lock().unwrap();
    assert_eq!(
        seen.len(),
        2,
        "the line-8 probe runs only if the post-`iocInit` \
         `callbackSetQueueSize` was accepted, which C refuses: {seen:?}"
    );
    assert_eq!(
        seen[0],
        (false, None, None),
        "the line before `iocInit` must find no sizes — anything that fixed \
         them has already eaten this script's `callbackSetQueueSize`"
    );
    assert_eq!(
        seen[1],
        (true, Some(5000), Some(5001)),
        "the build must take the sizes the script asked for"
    );
}
