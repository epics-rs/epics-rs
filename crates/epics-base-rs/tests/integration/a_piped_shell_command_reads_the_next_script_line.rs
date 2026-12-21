//! A command that reads stdin in a shell fed from a pipe gets the script's
//! next line, which the shell then does not run: C's `epicsReadline` and
//! the command read one `FILE` (`seq_qry.c` `userInput`'s `fgets(stdin)`
//! under `softIoc < st.cmd`). It must not wait on the shell's own read.

use std::io::Write;
use std::process::Stdio;
use std::sync::Arc;
use std::time::{Duration, Instant};

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::iocsh::IocShell;
use epics_base_rs::server::iocsh::registry::{ArgValue, CommandDef, CommandOutcome};

/// The prompt the shell prints before every read, taken out of its output.
const PROMPT: &str = "epics> ";

#[test]
fn child_shell() {
    if !own_process::is_child() {
        return;
    }
    // RTEMS-EXEC-MODEL-ALLOW(1): the runtime only captures the shell's bridge.
    let rt = tokio::runtime::Runtime::new().unwrap();
    let bridge = {
        let _guard = rt.enter();
        epics_base_rs::runtime::task::BlockingBridge::capture()
    };
    let shell = IocShell::new(Arc::new(PvDatabase::new()), bridge);
    shell.register(CommandDef::new(
        "readAnswer",
        Vec::new(),
        "readAnswer - print the next line of stdin",
        |_: &[ArgValue], _ctx: &_| {
            let mut answer = String::new();
            std::io::stdin().read_line(&mut answer).unwrap();
            println!("answer: {}", answer.trim_end());
            Ok(CommandOutcome::Continue)
        },
    ));
    shell.run_repl().unwrap();
}

#[test]
fn a_piped_shell_command_reads_the_next_script_line() {
    let mut child =
        own_process::Child::new("a_piped_shell_command_reads_the_next_script_line::child_shell");
    child
        .command()
        .env("IOCSH_PS1", PROMPT)
        .stdin(Stdio::piped());
    let mut child = child.spawn();
    let mut stdin = child.process().stdin.take().unwrap();
    stdin
        .write_all(b"readAnswer\nnotACommand\necho after\n")
        .unwrap();
    drop(stdin);

    let deadline = epics_base_rs::runtime::time::deadline_from_now(Duration::from_secs(60));
    while child.process().try_wait().unwrap().is_none() {
        if Instant::now() > deadline {
            child.process().kill().unwrap();
            child.process().wait().unwrap();
            panic!("the shell hangs on a command that reads stdin");
        }
        std::thread::sleep(Duration::from_millis(20));
    }
    let output = child.wait_with_output();
    let out = String::from_utf8(output.stdout).unwrap();
    let err = String::from_utf8(output.stderr).unwrap();
    let out = out.replace(PROMPT, "");
    assert!(out.contains("answer: notACommand\nafter\n"), "{out}");
    assert!(!err.contains("notACommand"), "{err}");
}
