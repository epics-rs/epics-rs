//! `seqStart`, and the hold on iocRun until kohzuCtl waits for a command.

use std::sync::Arc;
use std::time::{Duration, Instant};

use epics_base_rs::server::ioc_app::IocApplication;
use epics_base_rs::server::iocsh::registry::{
    ArgDesc, ArgType, ArgValue, CommandContext, CommandDef, CommandOutcome,
};
use epics_libcom_rs::runtime::time::deadline_from_now;
use epics_seq_rs::{SeqThreadId, seq_idle_state};
use parking_lot::Mutex;

const KOHZU_CTL_HOLD: Duration = Duration::from_secs(30);

/// Register `seqStart` and an after-init hook that holds iocRun, and so the
/// servers and the shell, until each kohzuCtl it started waits for a
/// command. Until then init's Manual put, the one its own yOffset echo
/// repeats, and waitForCmndEnter's efClears drop a client's Auto or move.
/// Register it after the hook that starts the motors' polling: init waits
/// for their readbacks.
pub fn register_seq_start(app: IocApplication) -> IocApplication {
    let started: Arc<Mutex<Vec<(String, SeqThreadId)>>> = Arc::default();
    let recorded = started.clone();
    app.register_startup_command(CommandDef::new(
        "seqStart",
        vec![
            ArgDesc {
                name: "program",
                arg_type: ArgType::String,
            },
            ArgDesc {
                name: "macros",
                arg_type: ArgType::String,
            },
        ],
        "seqStart program macros - Start an optics SNL program",
        move |args: &[ArgValue], ctx: &CommandContext| {
            let program = match &args[0] {
                ArgValue::String(s) => s.to_str()?.to_owned(),
                _ => return Err("expected program name".into()),
            };
            let macros = match &args[1] {
                ArgValue::String(s) => s.to_str()?.to_owned(),
                _ => return Err("expected macros string".into()),
            };
            // seq_cmd.c:162: a plain printf, and no error status.
            match optics_rs::seq_runner::seq_start(&program, &macros, ctx.bridge(), ctx.db()) {
                Ok(Some(tid)) => recorded.lock().push((program, tid)),
                Ok(None) => {}
                Err(e) => ctx.console_println(&e),
            }
            Ok(CommandOutcome::Continue)
        },
    ))
    .register_after_init(move || {
        let deadline = deadline_from_now(KOHZU_CTL_HOLD);
        for (_, tid) in started.lock().iter().filter(|(p, _)| p == "kohzuCtl") {
            while seq_idle_state(*tid) != Some("waitForCmnd") {
                if Instant::now() >= deadline {
                    epics_base_rs::stderr_println!(
                        "kohzuCtl is not waiting for a command after {KOHZU_CTL_HOLD:?}; \
                         starting anyway"
                    );
                    return;
                }
                std::thread::sleep(Duration::from_millis(10));
            }
        }
    })
}
