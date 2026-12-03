//! `stateRecord.c:84-90` warns through `errlogPrintf`, so `eltc 0` before
//! `iocInit` silences it. softIoc R7.0.10 on `record(state, "T1") {}`:
//! with `eltc 1`, stderr carries the three lines pinned below; with `eltc 0`,
//! stderr is empty.
//!
//! Unix only: the console is the process stderr, reached by pointing fd 2 at a
//! file and putting it back.

#![cfg(unix)]

use std::collections::HashMap;

use epics_base_rs::server::ioc_builder::IocBuilder;

const SOFTIOC: &str = "WARNING: Using deprecated record type \"state\" for record \"T1\".\n\
This record type will be removed beginning with EPICS 7.1. Please replace it\n\
by a stringin record.\n";

#[epics_macros_rs::epics_test]
async fn eltc_0_keeps_the_warning_off_the_console_and_on_the_errlog() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let errlog = epics_base_rs::runtime::log::ErrlogCapture::start();
    epics_base_rs::runtime::log::eltc(false);

    let builder = IocBuilder::new()
        .db_string("record(state, \"T1\") {}\n", &HashMap::new())
        .unwrap();
    let err_sink = own_process::FdCapture::new(2);
    let built = builder.build().await;
    epics_base_rs::runtime::log::errlog_flush();
    let stderr = err_sink.finish();
    built.unwrap();

    let err = stderr;
    assert!(!err.contains("deprecated"), "stderr was:\n{err}");
    let log = errlog.finish().concat();
    assert!(log.contains(SOFTIOC), "errlog heard:\n{log}");
}
