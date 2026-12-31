//! `iocInit` says on its own thread what is wrong with an IOC's files. A full
//! CPU keeps errlog's worker from its turn: no such line may hold up the boot.
#![cfg(unix)]

use epics_base_rs::runtime::log::{errlog_add_listener, errlog_printf, install_console_subscriber};
use epics_base_rs::server::ioc_app::IocApplication;
use epics_base_rs::server::ioc_app::init_hooks::{InitHookState, init_hook_register};
use epics_base_rs::server::ioc_builder::IocBuilder;
use fact_budget::FACT_BUDGET;
use own_process::FdCapture;
use std::sync::mpsc::channel;
use std::sync::{Arc, Mutex};

/// Raises a line from inside the coming build while errlog's worker is held in
/// a listener. The slot gets what stderr shows before the worker goes on.
fn log_from_the_build(err: Arc<FdCapture>) -> Arc<Mutex<Option<String>>> {
    let shown = Arc::new(Mutex::new(None));
    let slot = shown.clone();
    init_hook_register(Arc::new(move |state| {
        if state != InitHookState::AfterInitDatabase {
            return;
        }
        let (open, gate) = channel::<()>();
        let (entered, in_the_listener) = channel();
        let gate = Mutex::new(gate);
        errlog_add_listener(move |_| {
            let _ = entered.send(());
            let _ = gate.lock().unwrap().recv();
        });
        std::thread::spawn(|| errlog_printf("held\n"));
        in_the_listener
            .recv_timeout(FACT_BUDGET)
            .expect("errlog's worker reaches the listener");

        let (logged, goes_on) = channel::<()>();
        let (err, slot) = (err.clone(), slot.clone());
        let opener = std::thread::spawn(move || {
            if goes_on.recv_timeout(FACT_BUDGET).is_ok() {
                *slot.lock().unwrap() = Some(err.text());
            }
            drop(open);
        });
        tracing::warn!(target: "a", "from iocInit");
        let _ = logged.send(());
        opener.join().unwrap();
    }));
    shown
}

fn check(shown: &Mutex<Option<String>>) {
    let shown = shown.lock().unwrap().take();
    let shown = shown.expect("iocInit waits for errlog's worker");
    assert!(shown.contains("WARN  a: from iocInit\n"), "{shown}");
}

#[epics_macros_rs::epics_test]
async fn an_application_s_ioc_init_writes_its_line_itself() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    assert!(install_console_subscriber());
    let shown = log_from_the_build(Arc::new(FdCapture::new(2)));
    IocApplication::new()
        .port(0)
        .run(|_config| async move { Ok(()) })
        .await
        .unwrap();
    check(&shown);
}

#[epics_macros_rs::epics_test]
async fn a_builder_s_ioc_init_writes_its_line_itself() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    assert!(install_console_subscriber());
    let shown = log_from_the_build(Arc::new(FdCapture::new(2)));
    let _ioc = IocBuilder::new().build_ioc().await.unwrap();
    check(&shown);
}
