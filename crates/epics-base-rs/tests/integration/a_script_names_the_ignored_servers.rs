//! C asks `EPICS_IOC_IGNORE_SERVERS` in `dbRegisterServer`
//! (`dbServer.c:30-72`), which a site's `st.cmd` runs in its
//! `*_registerRecordDeviceDriver` line, after its `epicsEnvSet`.

use std::sync::{Arc, Mutex};

use epics_base_rs::error::CaError;
use epics_base_rs::server::db_server::{
    DbServer, announce_serving, db_register_server, dbsr, server_init,
};
use epics_base_rs::server::ioc_app::{IocApplication, ServerInitArgs};
use epics_base_rs::server::iocsh::registry::{
    ArgValue, CommandContext, CommandDef, CommandOutcome,
};

const IGNORE: &str = "EPICS_IOC_IGNORE_SERVERS";

/// Whether the server `probe` is on `dbsr`'s list, asked in a script after
/// `line` and again after `iocInit`, and whether its init ran.
async fn listed_and_initialised(line: &str) -> ([bool; 2], bool) {
    let listed = Arc::new(Mutex::new(Vec::new()));
    let seen = listed.clone();
    let ask = move |_: &[ArgValue], _: &CommandContext| {
        let lines = Mutex::new(String::new());
        dbsr(0, &|line| lines.lock().unwrap().push_str(line));
        let lines = lines.into_inner().unwrap();
        seen.lock().unwrap().push(lines.contains("Server 'probe'"));
        Ok(CommandOutcome::Continue)
    };
    for name in ["probe", "other"] {
        assert!(db_register_server(DbServer {
            name,
            report: None,
            client: None,
            init: Some(server_init(|_: ServerInitArgs| async {
                Ok::<_, CaError>(())
            })),
        }));
    }
    let initialised = Arc::new(Mutex::new(false));
    let ran = initialised.clone();
    IocApplication::new()
        .port(0)
        .register_startup_command(CommandDef::new("ask", vec![], "ask", ask))
        .startup_line(line)
        .startup_line("ask")
        .startup_line("iocInit")
        .startup_line("ask")
        .run(move |mut config| async move {
            *ran.lock().unwrap() = config.servers.take::<()>("probe").is_some();
            for name in ["probe", "other"] {
                announce_serving(name);
            }
            Ok(())
        })
        .await
        .expect("the IOC runs");
    let listed = listed.lock().unwrap().clone();
    let initialised = *initialised.lock().unwrap();
    (listed.try_into().expect("asked twice"), initialised)
}

#[epics_macros_rs::epics_test]
async fn a_server_the_script_ignores_is_not_started() {
    if own_process::rerun_with_env(&[(IGNORE, None::<&str>)]) {
        return;
    }
    let line = format!(r#"epicsEnvSet("{IGNORE}", "rsrv probe")"#);
    assert_eq!(listed_and_initialised(&line).await, ([false; 2], false));
}

#[epics_macros_rs::epics_test]
async fn a_server_the_script_no_longer_ignores_is_started() {
    if own_process::rerun_with_env(&[(IGNORE, "probe")]) {
        return;
    }
    let line = format!(r#"epicsEnvUnset("{IGNORE}")"#);
    assert_eq!(listed_and_initialised(&line).await, ([true; 2], true));
}
