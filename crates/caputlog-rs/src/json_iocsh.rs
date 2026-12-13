//! C `caPutJsonLogShellCommands.cpp` and `caPutJsonLog.dbd`.

use std::sync::atomic::Ordering;

use epics_base_rs::server::iocsh::register_command;
use epics_base_rs::server::iocsh::registry::{
    ArgDesc, ArgType, ArgValue, CommandContext, CommandDef, CommandOutcome, CommandResult, dval,
    ival, sval,
};
use epics_base_rs::server::iocsh::vars::{VarAccess, VarDef, register_variable};
use epics_libcom_rs::runtime::log::{ERL_ERROR, errlog_printf};

use crate::REGISTER_DONE;
use crate::iocsh::ERL_WARNING;
use crate::json::{CA_PUT_LOG_JSON_MSG_QUEUE_SIZE, json_log};

fn arg(name: &'static str, arg_type: ArgType) -> ArgDesc {
    ArgDesc { name, arg_type }
}

/// What `caPutJsonLog.dbd` registers: `variable(caPutLogJsonMsgQueueSize,
/// int)` and `registrar(caPutJsonLogRegister)`.
pub fn register_caputjsonlog_dbd() {
    register_variable(VarDef {
        name: "caPutLogJsonMsgQueueSize",
        access: VarAccess::Int {
            get: || i64::from(CA_PUT_LOG_JSON_MSG_QUEUE_SIZE.load(Ordering::Relaxed)),
            set: |v| CA_PUT_LOG_JSON_MSG_QUEUE_SIZE.store(v as i32, Ordering::Relaxed),
        },
    });
    ca_put_json_log_register();
}

/// C `caPutJsonLogRegister` (`caPutJsonLogShellCommands.cpp:142-170`). A
/// second call registers again where C skips it, so the commands outlive an
/// `iocshFree`. `caPutJsonLogReconf` takes the burst timeout it reads, which
/// C's one-argument definition (`:62`) leaves to whatever its argument buffer
/// held.
fn ca_put_json_log_register() {
    if REGISTER_DONE.load(Ordering::Acquire) == 1 {
        errlog_printf(&format!(
            "{ERL_WARNING}: Registration of caPutJsonLog commands skipped, as\n  \
             the caPutLog commands have already been registered.\n  \
             This IOC may have been built with both 'caPutJsonLog.dbd'\n  \
             and 'caPutLog.dbd', please rebuild it using only one.\n"
        ));
        return;
    }
    register_command(CommandDef::new(
        "caPutJsonLogInit",
        vec![
            arg("address", ArgType::String),
            arg("config", ArgType::Int),
            arg("burst timeout", ArgType::Double),
        ],
        "",
        |args: &[ArgValue], ctx: &CommandContext| -> CommandResult {
            if let Some(log) = json_log() {
                log.initialize(
                    ctx.db(),
                    sval(args, 0).map(|s| s.as_bytes()),
                    ival(args, 1) as i32,
                    dval(args, 2),
                );
            }
            Ok(CommandOutcome::Continue)
        },
    ));
    register_command(CommandDef::new(
        "caPutJsonLogReconf",
        vec![
            arg("config", ArgType::Int),
            arg("burst timeout", ArgType::Double),
        ],
        "",
        |args: &[ArgValue], _: &CommandContext| -> CommandResult {
            if let Some(log) = json_log() {
                log.reconfigure(ival(args, 0) as i32, dval(args, 1));
            }
            Ok(CommandOutcome::Continue)
        },
    ));
    register_command(CommandDef::new(
        "caPutJsonLogShow",
        vec![arg("level", ArgType::Int)],
        "",
        |args: &[ArgValue], _: &CommandContext| -> CommandResult {
            if let Some(log) = json_log() {
                log.report(ival(args, 0) as i32);
            }
            Ok(CommandOutcome::Continue)
        },
    ));
    register_command(CommandDef::new(
        "caPutLogInit",
        vec![],
        "",
        |_: &[ArgValue], ctx: &CommandContext| -> CommandResult {
            ctx.eprintln(&format!(
                "{ERL_ERROR}: The caPutLog module is configured for JSON put-logging,\n  \
                 only caPutJsonLog* commands are available. To use the plain\n  \
                 put-log format rebuild this IOC with 'caPutLog.dbd' instead\n  \
                 of 'caPutJsonLog.dbd'."
            ));
            Ok(CommandOutcome::Failed)
        },
    ));
    register_command(CommandDef::new(
        "caPutJsonLogAddMetadata",
        vec![
            arg("property", ArgType::String),
            arg("value", ArgType::String),
        ],
        "",
        |args: &[ArgValue], _: &CommandContext| -> CommandResult {
            if let Some(log) = json_log() {
                log.add_metadata(
                    sval(args, 0).map(|s| s.as_bytes()),
                    sval(args, 1).map(|s| s.as_bytes()),
                );
            }
            Ok(CommandOutcome::Continue)
        },
    ));
    register_command(CommandDef::new(
        "caPutJsonLogSetBurstTimeout",
        vec![arg("burst timeout", ArgType::Double)],
        "",
        |args: &[ArgValue], _: &CommandContext| -> CommandResult {
            if let Some(log) = json_log() {
                log.set_burst_timeout(dval(args, 0));
            }
            Ok(CommandOutcome::Continue)
        },
    ));
    REGISTER_DONE.store(2, Ordering::Release);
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
    async fn the_registrar_adds_the_json_commands_and_the_queue_knob() {
        let bridge = epics_base_rs::runtime::task::BlockingBridge::capture();
        let errlog = errlog_lines();
        std::thread::spawn(move || {
            register_caputjsonlog_dbd();
            assert_eq!(REGISTER_DONE.load(Ordering::Relaxed), 2);
            let shell = IocShell::new(Arc::new(PvDatabase::new()), bridge);
            let (out, err) = (Captured::default(), Captured::default());
            let run = |line: &str| {
                redirect_stdout(out.clone(), || {
                    redirect_stderr(err.clone(), || shell.execute_line(line))
                })
            };

            // caPutJsonLogShellCommands.cpp:91-101.
            assert!(matches!(run("caPutLogInit"), Ok(CommandOutcome::Failed)));
            assert_eq!(
                err.take(),
                "\x1b[31;1mERROR\x1b[0m: The caPutLog module is configured for JSON \
                 put-logging,\n  only caPutJsonLog* commands are available. To use the \
                 plain\n  put-log format rebuild this IOC with 'caPutLog.dbd' instead\n  \
                 of 'caPutJsonLog.dbd'.\n"
            );
            // caPutJsonLogTask.cpp:58-70: no queue, no logger, asked again
            // by every command.
            assert!(matches!(
                run("var caPutLogJsonMsgQueueSize 0"),
                Ok(CommandOutcome::Continue)
            ));
            assert!(matches!(
                run("caPutJsonLogShow 0"),
                Ok(CommandOutcome::Continue)
            ));
            assert!(matches!(
                run("var caPutLogJsonMsgQueueSize 10"),
                Ok(CommandOutcome::Continue)
            ));
            // :109-125.
            assert!(matches!(
                run("caPutJsonLogShow 0"),
                Ok(CommandOutcome::Continue)
            ));
            assert_eq!(out.take(), "");
            assert!(matches!(
                run("caPutJsonLogAddMetadata key value"),
                Ok(CommandOutcome::Continue)
            ));
            assert_eq!(
                json_log()
                    .unwrap()
                    .metadata()
                    .get(&b"key"[..])
                    .map(Vec::as_slice),
                Some(&b"value"[..])
            );
            assert!(matches!(
                run("caPutJsonLogAddMetadata key"),
                Ok(CommandOutcome::Continue)
            ));
            assert!(json_log().unwrap().metadata().is_empty());

            // :155-161: caPutLog's registrar ran first.
            REGISTER_DONE.store(1, Ordering::Relaxed);
            ca_put_json_log_register();
            assert_eq!(REGISTER_DONE.load(Ordering::Relaxed), 1);
        })
        .join()
        .unwrap();
        errlog_flush();
        let errlog = errlog.lock().unwrap().clone();
        for want in [
            "caPutJsonLog: Failed to construct CA put JSON logger\n",
            "caPutJsonLog: no clients initialised\n",
            "WARNING: Registration of caPutJsonLog commands skipped, as\n  the caPutLog \
             commands have already been registered.\n  This IOC may have been built with \
             both 'caPutJsonLog.dbd'\n  and 'caPutLog.dbd', please rebuild it using only \
             one.\n",
        ] {
            assert!(errlog.contains(want), "{want:?} in {errlog}");
        }
    }
}
