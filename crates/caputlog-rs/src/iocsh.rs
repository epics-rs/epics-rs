//! C `caPutLogShellCommands.c` and `caPutLog.dbd`.

use std::sync::atomic::Ordering;

use epics_base_rs::server::iocsh::register_command;
use epics_base_rs::server::iocsh::registry::{
    ArgDesc, ArgType, ArgValue, CommandContext, CommandDef, CommandOutcome, CommandResult, dval,
    ival, sval,
};
use epics_base_rs::server::iocsh::vars::{VarAccess, VarDef, register_variable};
use epics_libcom_rs::runtime::log::{ERL_ERROR, errlog_printf};

use crate::REGISTER_DONE;
use crate::put_log::ca_put_log;
use crate::task::CA_PUT_LOG_DEBUG;

/// C `ERL_WARNING` (`errlog.h:292-306`).
pub(crate) const ERL_WARNING: &str = "\x1b[35;1mWARNING\x1b[0m";

fn arg(name: &'static str, arg_type: ArgType) -> ArgDesc {
    ArgDesc { name, arg_type }
}

/// What `caPutLog.dbd` registers: `variable(caPutLogDebug, int)` and
/// `registrar(caPutLogRegister)`.
pub fn register_caputlog_dbd() {
    register_variable(VarDef {
        name: "caPutLogDebug",
        access: VarAccess::Int {
            get: || i64::from(CA_PUT_LOG_DEBUG.load(Ordering::Relaxed)),
            set: |v| CA_PUT_LOG_DEBUG.store(v as i32, Ordering::Relaxed),
        },
    });
    ca_put_log_register();
}

/// C `caPutLogRegister` (`caPutLogShellCommands.c:117-145`). A second call
/// registers again where C skips it, so the commands outlive an `iocshFree`.
fn ca_put_log_register() {
    if REGISTER_DONE.load(Ordering::Acquire) == 2 {
        errlog_printf(&format!(
            "{ERL_WARNING}: Registration of caPutLog commands skipped, as\n  \
             the caPutJsonLog commands have already been registered.\n  \
             This IOC may have been built with both 'caPutJsonLog.dbd'\n  \
             and 'caPutLog.dbd', please rebuild it using only one.\n"
        ));
        return;
    }
    register_command(CommandDef::new(
        "caPutLogInit",
        vec![
            arg("address", ArgType::String),
            arg("config", ArgType::Int),
            arg("burst timeout", ArgType::Double),
        ],
        "",
        |args: &[ArgValue], ctx: &CommandContext| -> CommandResult {
            ca_put_log().init(
                ctx.db(),
                sval(args, 0).map(|s| s.as_bytes()),
                ival(args, 1) as i32,
                dval(args, 2),
            );
            Ok(CommandOutcome::Continue)
        },
    ));
    register_command(CommandDef::new(
        "caPutLogReconf",
        vec![
            arg("config", ArgType::Int),
            arg("burst timeout", ArgType::Double),
        ],
        "",
        |args: &[ArgValue], ctx: &CommandContext| -> CommandResult {
            if !ca_put_log().initialized() {
                ctx.println("caPutLog not initialized");
            } else {
                ca_put_log().reconf(ctx.db(), ival(args, 0) as i32, dval(args, 1));
            }
            Ok(CommandOutcome::Continue)
        },
    ));
    register_command(CommandDef::new(
        "caPutLogShow",
        vec![arg("level", ArgType::Int)],
        "",
        |args: &[ArgValue], ctx: &CommandContext| -> CommandResult {
            if !ca_put_log().initialized() {
                ctx.println("caPutLog not initialized");
            } else {
                ca_put_log().show(ival(args, 0) as i32);
            }
            Ok(CommandOutcome::Continue)
        },
    ));
    register_command(CommandDef::new(
        "caPutLogSetTimeFmt",
        vec![arg("format", ArgType::String)],
        "",
        |args: &[ArgValue], _: &CommandContext| -> CommandResult {
            let format = sval(args, 0).map(|s| s.to_str_lossy());
            ca_put_log().task().set_time_fmt(format.as_deref());
            Ok(CommandOutcome::Continue)
        },
    ));
    register_command(CommandDef::new(
        "caPutJsonLogInit",
        vec![],
        "",
        |_: &[ArgValue], ctx: &CommandContext| -> CommandResult {
            ctx.eprintln(&format!(
                "{ERL_ERROR}: The caPutLog module is configured for plain put-logging,\n  \
                 only caPutLog* commands are available. To use the new JSON\n  \
                 put-log format rebuild this IOC with 'caPutJsonLog.dbd'\n  \
                 instead of 'caPutLog.dbd'."
            ));
            Ok(CommandOutcome::Failed)
        },
    ));
    register_command(CommandDef::new(
        "caPutLogSetBurstTimeout",
        vec![arg("burst timeout", ArgType::Double)],
        "",
        |args: &[ArgValue], _: &CommandContext| -> CommandResult {
            ca_put_log().task().set_burst_timeout(dval(args, 0));
            Ok(CommandOutcome::Continue)
        },
    ));
    REGISTER_DONE.store(1, Ordering::Release);
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Arc;

    use epics_base_rs::server::database::PvDatabase;
    use epics_base_rs::server::iocsh::IocShell;
    use epics_libcom_rs::runtime::log::errlog_flush;
    use epics_libcom_rs::runtime::stdio::{redirect_stderr, redirect_stdout};

    use crate::put_log::tests::{Captured, errlog_lines};

    #[epics_base_rs::epics_test]
    async fn the_registrar_adds_the_commands_and_the_debug_knob() {
        let bridge = epics_base_rs::runtime::task::BlockingBridge::capture();
        let errlog = errlog_lines();
        std::thread::spawn(move || {
            register_caputlog_dbd();
            let shell = IocShell::new(Arc::new(PvDatabase::new()), bridge);
            let (out, err) = (Captured::default(), Captured::default());
            let run = |line: &str| {
                redirect_stdout(out.clone(), || {
                    redirect_stderr(err.clone(), || shell.execute_line(line))
                })
            };

            // caPutLogShellCommands.c:43-47, :63-67.
            for line in ["caPutLogShow 1", "caPutLogReconf 1 0"] {
                assert!(matches!(run(line), Ok(CommandOutcome::Continue)));
                assert_eq!(out.take(), "caPutLog not initialized\n");
            }
            // :91-101: an error, and the line fails.
            assert!(matches!(
                run("caPutJsonLogInit"),
                Ok(CommandOutcome::Failed)
            ));
            assert_eq!(
                err.take(),
                "\x1b[31;1mERROR\x1b[0m: The caPutLog module is configured for plain \
                 put-logging,\n  only caPutLog* commands are available. To use the new \
                 JSON\n  put-log format rebuild this IOC with 'caPutJsonLog.dbd'\n  \
                 instead of 'caPutLog.dbd'.\n"
            );
            assert!(matches!(
                run("var caPutLogDebug 3"),
                Ok(CommandOutcome::Continue)
            ));
            assert_eq!(CA_PUT_LOG_DEBUG.load(Ordering::Relaxed), 3);
            CA_PUT_LOG_DEBUG.store(0, Ordering::Relaxed);
            assert!(matches!(
                run("caPutLogSetTimeFmt T"),
                Ok(CommandOutcome::Continue)
            ));
            assert!(matches!(
                run("caPutLogSetBurstTimeout 2.5"),
                Ok(CommandOutcome::Continue)
            ));
            assert_eq!(REGISTER_DONE.load(Ordering::Relaxed), 1);

            // :138-144: caPutJsonLog's registrar ran first.
            REGISTER_DONE.store(2, Ordering::Relaxed);
            ca_put_log_register();
            assert_eq!(REGISTER_DONE.load(Ordering::Relaxed), 2);
        })
        .join()
        .unwrap();
        errlog_flush();
        let errlog = errlog.lock().unwrap().clone();
        assert!(
            errlog.contains(
                "WARNING: Registration of caPutLog commands skipped, as\n  the caPutJsonLog \
                 commands have already been registered.\n  This IOC may have been built with \
                 both 'caPutJsonLog.dbd'\n  and 'caPutLog.dbd', please rebuild it using only \
                 one.\n"
            ),
            "{errlog}"
        );
    }
}
