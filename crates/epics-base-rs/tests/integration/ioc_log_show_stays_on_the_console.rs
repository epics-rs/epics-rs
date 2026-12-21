//! logClient.c does not include `epicsStdio.h`, so `iocLogShow`'s lines stay
//! on the process's stdout under `iocLogShow > f`. C oracle (`oracleStdIoc`
//! with a listener on `EPICS_IOC_LOG_PORT`): `f` empty, the lines on the
//! console. The log client is once per process, so the shell runs in a child.

use std::sync::Arc;

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::iocsh::IocShell;

const CHILD: &str = "IOC_LOG_SHOW_STAYS_ON_THE_CONSOLE_FILE";

#[epics_macros_rs::epics_test]
async fn child_shell() {
    if !own_process::is_child() {
        return;
    }
    let file = std::env::var_os(CHILD).unwrap();
    let server = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
    let port = server.local_addr().unwrap().port();
    unsafe {
        std::env::set_var("EPICS_IOC_LOG_INET", "127.0.0.1");
        std::env::set_var("EPICS_IOC_LOG_PORT", port.to_string());
    }
    let bridge = epics_base_rs::runtime::task::BlockingBridge::capture();
    // iocsh reads an unquoted `\` as an escape, as C `split()` does.
    let file = file.into_string().unwrap().replace('\\', "/");
    std::thread::spawn(move || {
        let shell = IocShell::new(Arc::new(PvDatabase::new()), bridge);
        shell.execute_line("iocLogInit").unwrap();
        let _peer = server.accept().unwrap();
        shell
            .execute_line(format!("iocLogShow 0 > {file}"))
            .unwrap();
    })
    .join()
    .unwrap();
}

#[test]
fn ioc_log_show_s_lines_stay_on_the_console() {
    let dir = tempfile::tempdir().unwrap();
    let file = dir.path().join("f.txt");
    let mut child = own_process::Child::new("ioc_log_show_stays_on_the_console::child_shell");
    child.command().env(CHILD, &file);
    let out = child.output();
    assert!(out.status.success(), "{out:?}");
    assert_eq!(std::fs::read_to_string(&file).unwrap(), "");
    let console = String::from_utf8_lossy(&out.stdout);
    assert!(
        console.contains("log client: ") && console.contains(" log server at '127.0.0.1:"),
        "{console}"
    );
}
