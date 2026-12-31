//! However a line reaches the shell, its command runs while errlog's worker is
//! held up: a full CPU keeps the worker from its turn, not an operator's `dbpf`.

use epics_base_rs::runtime::log::{errlog_add_listener, errlog_printf};
use epics_base_rs::runtime::task::{BlockingBridge, set_thread_ok_to_block};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::iocsh::IocShell;
use epics_base_rs::server::iocsh::registry::{ArgValue, CommandDef, CommandOutcome};
use fact_budget::FACT_BUDGET;
use std::io::Write;
use std::process::Stdio;
use std::sync::{Arc, Mutex, mpsc};

#[test]
fn a_command_waits_for_no_queued_log_line() {
    if !own_process::is_child() {
        let mut child = own_process::Child::of_this_test();
        child.command().stdin(Stdio::piped());
        let mut child = child.spawn();
        let mut stdin = child.process().stdin.take().unwrap();
        stdin.write_all(b"probe\n").unwrap();
        drop(stdin);
        let out = child.wait_with_output();
        let err = String::from_utf8_lossy(&out.stderr);
        assert!(out.status.success(), "{err}");
        return;
    }
    // RTEMS-EXEC-MODEL-ALLOW(1): the runtime only captures the shell's bridge.
    let rt = tokio::runtime::Runtime::new().unwrap();
    let bridge = {
        let _guard = rt.enter();
        BlockingBridge::capture()
    };
    let shell = IocShell::new(Arc::new(PvDatabase::new()), bridge);
    let dir = tempfile::tempdir().unwrap();
    let script = dir.path().join("probe.cmd");
    std::fs::write(&script, "probe\n").unwrap();
    let script = script.to_str().unwrap();

    let order = Arc::new(Mutex::new(Vec::new()));
    let (entered, in_the_listener) = mpsc::channel();
    let (open, gate) = mpsc::channel::<()>();
    let gate = Mutex::new(gate);
    let heard = order.clone();
    errlog_add_listener(move |line| {
        let _ = entered.send(());
        let _ = gate.lock().unwrap().recv();
        heard.lock().unwrap().push(line.trim_end().to_owned());
    });
    let (started, starts) = mpsc::channel();
    let starts = Arc::new(Mutex::new(starts));
    let ran = order.clone();
    shell.register(CommandDef::new(
        "probe",
        Vec::new(),
        "probe",
        move |_: &[ArgValue], _ctx: &_| {
            ran.lock().unwrap().push("probe".to_owned());
            let _ = started.send(());
            Ok(CommandOutcome::Continue)
        },
    ));

    let command = "iocshCmd(\"probe\")";
    // Outside quotes the shell drops the backslashes of a Windows path.
    let include = format!("< \"{script}\"");
    // An argv line and a lone line run outside any `iocshBody`, on a thread
    // that says itself whether it may block.
    let ways: [(&str, bool, &dyn Fn()); 7] = [
        ("a line", true, &|| {
            shell.execute_line("probe").unwrap();
        }),
        ("an argv line", true, &|| {
            shell.execute_line_reported("probe").unwrap()
        }),
        ("a script", false, &|| shell.execute_script(script).unwrap()),
        ("< script", false, &|| {
            shell.execute_line(&include).unwrap();
        }),
        ("iocshCmd()", false, &|| {
            shell.iocsh_cmd("probe").unwrap();
        }),
        ("the iocshCmd command", false, &|| {
            shell.execute_line(command).unwrap();
        }),
        ("the prompt", false, &|| shell.run_repl().unwrap()),
    ];
    for (way, may_block, run) in ways {
        order.lock().unwrap().clear();
        set_thread_ok_to_block(false);
        errlog_printf("queued\n");
        in_the_listener
            .recv_timeout(FACT_BUDGET)
            .expect("errlog's worker reaches the listener");
        let (open, starts) = (open.clone(), starts.clone());
        let opener = std::thread::spawn(move || {
            let _ = starts.lock().unwrap().recv_timeout(FACT_BUDGET);
            open.send(()).unwrap();
        });
        set_thread_ok_to_block(may_block);
        run();
        opener.join().unwrap();
        epics_base_rs::runtime::log::errlog_flush();
        assert_eq!(*order.lock().unwrap(), ["probe", "queued"], "{way}");
    }
}
