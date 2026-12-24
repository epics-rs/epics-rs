//! pvxs binds its server in `pvxsBaseRegistrar` (`ioc/iochooks.cpp:498`),
//! before the startup script, and starts it at `initHookAfterIocRunning`
//! (`:374-379`). Measured on softIocPVX 1.5.3: a held TCP 5075 falls back and
//! `PVXS_SERVER_PORT` names the fallback port from the script's first line; a
//! held UDP 5076 prints `Error in pvxsBaseRegistrar` before `Starting iocInit`
//! and the IOC runs without pvAccess, nor QSRV2 in `dbsr`: the throw skips
//! `initHookRegister(&pvxsInitHook)` (`:501`), whose `initHookAtBeginning`
//! joins it. On either backend.

use std::sync::{Arc, Mutex};
use std::time::Duration;

use epics_base_rs::server::ioc_app::{IocApplication, RunOutcome};
use epics_base_rs::server::iocsh::registry::{
    ArgValue, CommandContext, CommandDef, CommandOutcome,
};
use epics_pva_rs::server::PvaServer;
use epics_pva_rs::server::iocsh::{PVXS_SERVER, PvxsServer, pvxs_base_registrar};

/// A startup command that records `PVXS_SERVER_PORT` as the script sees it.
fn read_port(into: Arc<Mutex<Option<String>>>) -> CommandDef {
    CommandDef::new(
        "readPort",
        vec![],
        "readPort",
        move |_: &[ArgValue], _: &CommandContext| {
            *into.lock().unwrap() = epics_base_rs::runtime::env::get_lossy("PVXS_SERVER_PORT");
            Ok(CommandOutcome::Continue)
        },
    )
}

/// What `dbsr` prints at `level`.
fn dbsr(level: u32) -> Vec<String> {
    let lines = std::cell::RefCell::new(Vec::new());
    epics_base_rs::server::db_server::dbsr(level, &|l| lines.borrow_mut().push(l.to_string()));
    lines.into_inner()
}

/// The layers `dbsr` lists.
pub(crate) fn db_servers() -> Vec<String> {
    dbsr(0)
        .into_iter()
        .filter(|l| l.starts_with("Server '"))
        .collect()
}

/// Loopback only, no beacons, both ports from the kernel.
pub(crate) const PVAS_ENV: [(&str, Option<&str>); 6] = [
    ("EPICS_PVAS_INTF_ADDR_LIST", Some("127.0.0.1")),
    ("EPICS_PVAS_AUTO_BEACON_ADDR_LIST", Some("NO")),
    ("EPICS_PVAS_BEACON_ADDR_LIST", Some("")),
    ("EPICS_PVAS_SERVER_PORT", Some("0")),
    ("EPICS_PVAS_BROADCAST_PORT", Some("0")),
    ("PVXS_SERVER_PORT", None),
];

#[epics_macros_rs::epics_test]
async fn the_script_sees_the_port_the_registrar_holds() {
    if own_process::rerun_with_env(&PVAS_ENV) {
        return;
    }
    let seen = Arc::new(Mutex::new(None));
    let app = pvxs_base_registrar(
        IocApplication::new()
            .port(0)
            .register_startup_command(read_port(seen.clone()))
            .startup_line("readPort")
            .startup_line("iocInit"),
    );
    let port = seen.clone();
    let outcome = app
        .run_outcome(move |mut config| async move {
            let port: u16 = port
                .lock()
                .unwrap()
                .as_deref()
                .expect("PVXS_SERVER_PORT is set before the script")
                .parse()
                .unwrap();
            let _held = config
                .servers
                .take::<PvxsServer>(PVXS_SERVER)
                .expect("the registrar hands its server to the runner");
            // The listener the registrar bound queues the connection although
            // nothing serves it yet.
            std::net::TcpStream::connect(("127.0.0.1", port))
                .expect("the registrar's listener holds the port");
            assert_eq!(db_servers(), ["Server 'qsrv2'"]);
            // QSRV2's report is `pvxsr`'s (`qReport`); softIocPVX's `dbsr` prints
            // the `EPICS_PVAS_*` lines and a `Source:` line per source under it.
            let handle = epics_pva_rs::server::iocsh::pvxs_report().expect("the bound server");
            let mut report = vec!["Server state: running".to_string(), "Server 'qsrv2'".into()];
            report.extend(handle.pvxs_config().lines().map(str::to_string));
            report.extend(
                (handle.source_list().into_iter())
                    .map(|(name, prio)| format!("Source: {name} prio={prio} ")),
            );
            assert_eq!(dbsr(0), report);
            epics_base_rs::server::db_server::announce_serving(PVXS_SERVER);
            Ok(())
        })
        .await
        .expect("the IOC runs");
    assert_eq!(outcome, RunOutcome::Served);
}

#[epics_macros_rs::epics_test]
async fn a_held_search_port_leaves_the_ioc_without_pvaccess() {
    if own_process::rerun_with_env(&PVAS_ENV) {
        return;
    }
    // pvxs binds the search port on the wildcard with fanout
    // (`udp_collector.cpp:136-151`), which a plain loopback socket refuses
    // only on Linux.
    let held = named_port::HeldPort::closed_udp();
    // SAFETY: no other thread of the child reads the environment.
    unsafe { own_process::set_in_own_process("EPICS_PVAS_BROADCAST_PORT", held.port.to_string()) };
    let seen = Arc::new(Mutex::new(None));
    let app = pvxs_base_registrar(
        IocApplication::new()
            .port(0)
            .register_startup_command(read_port(seen.clone()))
            .startup_line("readPort")
            .startup_line("iocInit"),
    );
    let outcome = app
        .run_outcome(move |mut config| async move {
            assert_eq!(*seen.lock().unwrap(), None, "no server, no port");
            assert_eq!(db_servers(), Vec::<String>::new());
            let server = PvaServer::from_parts(config.db, None, None, None)
                .bound_at_registrar(&mut config.servers);
            // Serving nothing is pending until the runner ends; a server that
            // bound for itself here would fail on the held port at once.
            assert!(
                epics_base_rs::runtime::task::timeout(Duration::from_millis(300), server.run())
                    .await
                    .is_err(),
                "the runner tried to serve pvAccess the registrar could not bind"
            );
            Ok(())
        })
        .await
        .expect("iocInit and iocRun do not fail on the PVA port");
    assert_eq!(outcome, RunOutcome::Served);
    drop(held);
}
