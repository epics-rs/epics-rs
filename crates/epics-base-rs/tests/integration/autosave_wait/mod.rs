//! Test-only iocsh commands that hold a script until the save_restore task
//! has got somewhere, so the script's order against the task is what the task
//! did, not what a sleep made likely. The C oracle's st.cmd of the same test
//! sleeps where ours waits.
//!
//! The task serves ops only after a whole pass (save_restore.c:1129-1131), so
//! a `wait_ops_served` straight after the first `create_*_set` also outlasts
//! that set's first `connect_list`; a later pass takes `wait_pass`.

use std::future::Future;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use epics_base_rs::runtime::task::{sleep, timeout};
use epics_base_rs::runtime::time::deadline_from_now;
use epics_base_rs::server::autosave::{AutosaveManager, AutosaveStartupConfig};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::iocsh::registry::{
    ArgDesc, ArgType, ArgValue, CommandContext, CommandDef, CommandOutcome, CommandResult, sval,
};
use fact_budget::FACT_BUDGET;

type Holder = Arc<Mutex<AutosaveStartupConfig>>;

/// `wait_ops_served`: until the task has served every op sent before it. The
/// line fails after [`FACT_BUDGET`].
pub fn wait_ops_served(holder: Holder) -> CommandDef {
    CommandDef::new(
        "wait_ops_served",
        vec![],
        "hold the script until the save_restore task has served every op sent before it",
        move |_args: &[ArgValue], ctx: &CommandContext| {
            let mgr = task(&holder)?;
            hold(ctx, "wait_ops_served", async { mgr.ops_served().await })
        },
    )
}

/// `wait_pass <record>`: until a pass that began after the line is over.
/// `record` is one the task puts in the tail of every pass (`report_status`):
/// the put processes it, so its TIME moves with a value that stays. The line
/// fails after [`FACT_BUDGET`].
pub fn wait_pass(holder: Holder) -> CommandDef {
    CommandDef::new(
        "wait_pass",
        vec![ArgDesc {
            name: "record",
            arg_type: ArgType::String,
        }],
        "hold the script until a whole pass of the save_restore task",
        move |args: &[ArgValue], ctx: &CommandContext| {
            let record = sval(args, 0)
                .and_then(|name| ctx.db().get_record(name.as_bytes()))
                .ok_or("wait_pass: no such record")?;
            let mgr = task(&holder)?;
            let put_at = || record.read().common.time;
            hold(ctx, "wait_pass", async {
                // Served means between two passes: the next put is a new one's.
                mgr.ops_served().await;
                let before = put_at();
                while put_at() == before {
                    sleep(Duration::from_millis(20)).await;
                }
                mgr.ops_served().await;
            })
        },
    )
}

fn task(holder: &Holder) -> Result<Arc<AutosaveManager>, String> {
    let manager = holder.lock().unwrap().manager.clone();
    manager.ok_or_else(|| "no save_restore task".to_string())
}

fn hold(ctx: &CommandContext, name: &str, until: impl Future<Output = ()>) -> CommandResult {
    match ctx.block_on(timeout(FACT_BUDGET, until)) {
        Ok(()) => Ok(CommandOutcome::Continue),
        Err(_) => Err(format!("{name}: not over in {FACT_BUDGET:?}")),
    }
}

/// Until the script's last line, `dbpf P:DONE 1`, for a `run` that must not
/// end the IOC under the lines that follow `iocInit`.
pub async fn script_done(db: &PvDatabase) {
    let deadline = deadline_from_now(FACT_BUDGET);
    while Instant::now() < deadline {
        if db.get_pv("P:DONE").is_ok_and(|v| v.text_g() == "1") {
            return;
        }
        sleep(Duration::from_millis(20)).await;
    }
    panic!("the script did not end in {FACT_BUDGET:?}");
}
