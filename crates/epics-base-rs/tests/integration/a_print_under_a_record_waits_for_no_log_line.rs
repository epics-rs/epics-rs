//! A command that prints with a record held, as `dbel` does, keeps the
//! record's scan waiting for no log line, however far behind errlog's worker is.

use epics_base_rs::runtime::log::{errlog_add_listener, errlog_printf};
use epics_base_rs::runtime::task::BlockingBridge;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::iocsh::IocShell;
use epics_base_rs::server::iocsh::registry::{
    ArgValue, CommandContext, CommandDef, CommandOutcome,
};
use epics_base_rs::server::records::ai::AiRecord;
use fact_budget::FACT_BUDGET;
use std::sync::{Arc, Mutex, mpsc};

#[test]
fn a_print_under_a_record_waits_for_no_log_line() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    // RTEMS-EXEC-MODEL-ALLOW(1): the runtime only captures the shell's bridge.
    let rt = tokio::runtime::Runtime::new().unwrap();
    let db = Arc::new(PvDatabase::new());
    rt.block_on(db.add_record("R", Box::new(AiRecord::new(0.0))))
        .unwrap();
    let bridge = {
        let _guard = rt.enter();
        BlockingBridge::capture()
    };

    let (entered, in_the_listener) = mpsc::channel();
    let (open, gate) = mpsc::channel::<()>();
    let gate = Mutex::new(gate);
    errlog_add_listener(move |_| {
        let _ = entered.send(());
        let _ = gate.lock().unwrap().recv();
    });
    let in_the_listener = Mutex::new(in_the_listener);
    let (held, holds) = mpsc::channel();
    let shell_db = db.clone();
    let shell = std::thread::spawn(move || {
        let shell = IocShell::new(shell_db, bridge);
        shell.register(CommandDef::new(
            "report",
            Vec::new(),
            "report",
            move |_: &[ArgValue], ctx: &CommandContext| {
                let rec = ctx.db().get_record("R").unwrap();
                let record = rec.read();
                std::thread::spawn(|| errlog_printf("raised by a scan\n"))
                    .join()
                    .unwrap();
                in_the_listener
                    .lock()
                    .unwrap()
                    .recv_timeout(FACT_BUDGET)
                    .expect("errlog's worker reaches the listener");
                let _ = held.send(());
                ctx.console_println("to the console");
                ctx.println("to the thread's stdout");
                ctx.console_eprintln("to the console's stderr");
                ctx.eprintln("to the thread's stderr");
                drop(record);
                Ok(CommandOutcome::Continue)
            },
        ));
        shell.iocsh_cmd("report").unwrap();
    });
    holds
        .recv_timeout(FACT_BUDGET)
        .expect("the command holds the record");
    let (got, scans) = mpsc::channel();
    let scan = std::thread::spawn(move || {
        drop(db.get_record("R").unwrap().write());
        let _ = got.send(());
    });
    let scanned = scans.recv_timeout(FACT_BUDGET);
    drop(open);
    shell.join().unwrap();
    scan.join().unwrap();
    assert!(scanned.is_ok(), "the scan waits for errlog's worker");
}
