//! C `rsrv_init` reads the CA server port inside `iocInit`
//! (`caservertask.c:491-499`), so an `epicsEnvSet` on an earlier `st.cmd` line
//! names it. The application object took the port when it was made, before any
//! line ran.

use std::sync::{Arc, Mutex};

use epics_base_rs::error::CaError;
use epics_base_rs::server::db_server::{
    DbServer, announce_serving, db_register_server, server_init,
};
use epics_base_rs::server::ioc_app::{IocApplication, ServerInitArgs};
use epics_base_rs::server::ioc_builder::IocBuilder;

/// The port the process starts with, which no server may be given.
const AT_START: [(&str, Option<&str>); 2] = [
    ("EPICS_CAS_SERVER_PORT", None),
    ("EPICS_CA_SERVER_PORT", Some("15064")),
];

/// List a server whose init gives back the port it was told.
fn register_probe() {
    assert!(db_register_server(DbServer {
        name: "probe",
        report: None,
        client: None,
        init: Some(server_init(|args: ServerInitArgs| async move {
            Ok::<_, CaError>(args.port)
        })),
    }));
}

/// The port `app` gives its server's init and its runner, with `line` in the
/// `st.cmd` ahead of `iocInit`.
async fn port_after(app: IocApplication, script: &str, line: &str) -> (Option<u16>, u16) {
    let path = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join(script);
    std::fs::write(&path, format!("{line}\niocInit\n")).expect("write the script");
    register_probe();
    let got = Arc::new(Mutex::new(None));
    let seen = got.clone();
    // iocsh reads an unquoted `\` as an escape, as C `split()` does.
    app.startup_script(&path.to_string_lossy().replace('\\', "/"))
        .run(move |mut config| async move {
            *seen.lock().unwrap() = Some((config.servers.take::<u16>("probe"), config.port));
            announce_serving("probe");
            Ok(())
        })
        .await
        .expect("the IOC runs");
    let got = got.lock().unwrap().take();
    got.expect("the runner ran")
}

#[epics_macros_rs::epics_test]
async fn epics_cas_server_port_in_the_script() {
    if own_process::rerun_with_env(&AT_START) {
        return;
    }
    let line = r#"epicsEnvSet("EPICS_CAS_SERVER_PORT", "16064")"#;
    assert_eq!(
        port_after(IocApplication::new(), "names_cas_server_port.cmd", line).await,
        (Some(16064), 16064)
    );
}

#[epics_macros_rs::epics_test]
async fn epics_ca_server_port_in_the_script() {
    if own_process::rerun_with_env(&AT_START) {
        return;
    }
    let line = r#"epicsEnvSet("EPICS_CA_SERVER_PORT", "16164")"#;
    assert_eq!(
        port_after(IocApplication::new(), "names_ca_server_port.cmd", line).await,
        (Some(16164), 16164)
    );
}

#[epics_macros_rs::epics_test]
async fn a_port_given_in_code_outlives_the_script() {
    if own_process::rerun_with_env(&AT_START) {
        return;
    }
    let line = r#"epicsEnvSet("EPICS_CAS_SERVER_PORT", "16064")"#;
    let app = IocApplication::new().port(17064);
    assert_eq!(
        port_after(app, "leaves_the_code_port.cmd", line).await,
        (Some(17064), 17064)
    );
}

/// The builder has no script; its `iocInit` is `build_ioc`.
#[epics_macros_rs::epics_test]
async fn an_ioc_builder_takes_the_port_at_build_ioc() {
    if own_process::rerun_with_env(&AT_START) {
        return;
    }
    register_probe();
    let builder = IocBuilder::new();
    epics_base_rs::runtime::env::set("EPICS_CAS_SERVER_PORT", "16264");
    let mut ioc = builder.build_ioc().await.expect("build");
    assert_eq!(ioc.servers().take::<u16>("probe"), Some(16264));
}
