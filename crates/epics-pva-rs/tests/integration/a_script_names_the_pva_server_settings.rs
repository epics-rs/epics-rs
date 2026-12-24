//! A site's `st.cmd` sets `EPICS_PVAS_*` ahead of the
//! `*_registerRecordDeviceDriver` line that calls `pvxsBaseRegistrar` in C
//! (pvxs `documentation/ioc.rst:14-17`). Here the registrar runs before the
//! script, so `iocInit` reads the settings again and, if they changed, binds
//! the server anew.

use std::io::Read;
use std::net::{Ipv4Addr, TcpStream, UdpSocket};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use epics_base_rs::runtime::{env, task};
use epics_base_rs::server::db_server::announce_serving;
use epics_base_rs::server::ioc_app::{IocApplication, IocRunConfig, RunOutcome};
use epics_base_rs::server::iocsh::registry::{
    ArgValue, CommandContext, CommandDef, CommandOutcome,
};
use epics_pva_rs::decode::{decode_search_response, try_parse_frame};
use epics_pva_rs::proto::{ByteOrder, Command, PvaHeader, WriteExt, encode_string_into};
use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
use epics_pva_rs::pvxs_log::{self, Level};
use epics_pva_rs::server::PvaServer;
use epics_pva_rs::server::iocsh::{
    PVXS_SERVER, PvxsServer, pvxs_add_pv, pvxs_base_registrar, pvxs_report,
};
use epics_pva_rs::server_native::SharedPV;
use fact_budget::FACT_BUDGET;
use named_port::HeldPort;
use named_port::verdict::held_texts;

use crate::pvxs_registrar_binds_before_the_script::{PVAS_ENV, db_servers};

const ORDER: ByteOrder = ByteOrder::Little;
const ADDED: &str = "SCRIPT:ADDED";

/// `PVXS_SERVER_PORT` as the script's first line sees it.
const EARLY: &str = "EARLY_PORT";

fn set(name: &str, value: impl std::fmt::Display) -> String {
    format!("epicsEnvSet(\"{name}\", \"{value}\")")
}

fn port_of(name: &str) -> Option<u16> {
    env::get_lossy(name).map(|port| port.parse().unwrap())
}

/// `runner` after an `st.cmd` of `script` and `iocInit`.
async fn after<F: Future<Output = ()> + Send + 'static>(
    app: IocApplication,
    script: &[String],
    runner: impl FnOnce(IocRunConfig) -> F + Send + 'static,
) {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("st.cmd");
    let head = set(EARLY, "$(PVXS_SERVER_PORT=)");
    std::fs::write(&path, format!("{head}\n{}\niocInit\n", script.join("\n"))).unwrap();
    // iocsh reads an unquoted `\` as an escape, as C `split()` does.
    let path = path.to_string_lossy().replace('\\', "/");
    let outcome = pvxs_base_registrar(app.port(0))
        .startup_script(&path)
        .run_outcome(move |config| async move {
            runner(config).await;
            Ok(())
        })
        .await
        .expect("the IOC runs");
    assert_eq!(outcome, RunOutcome::Served);
}

/// [`after`], with a server that does not serve; the port it holds.
async fn bound_after(script: &[String]) -> u16 {
    after(IocApplication::new(), script, |mut config| async move {
        let server = config.servers.take::<PvxsServer>(PVXS_SERVER).unwrap();
        let bound = pvxs_report().expect("a bound server").bound_tcp_port();
        for name in ["PVXS_SERVER_PORT", "PVAS_SERVER_PORT"] {
            assert_eq!(port_of(name), Some(bound), "{name}");
        }
        assert_eq!(db_servers(), ["Server 'qsrv2'"]);
        TcpStream::connect((Ipv4Addr::LOCALHOST, bound)).expect("the server holds its port");
        drop(server);
        announce_serving(PVXS_SERVER);
    })
    .await;
    port_of("PVXS_SERVER_PORT").unwrap()
}

fn command(name: &str, run: impl Fn() + Send + Sync + 'static) -> CommandDef {
    let run = move |_: &[ArgValue], _: &CommandContext| {
        run();
        Ok(CommandOutcome::Continue)
    };
    CommandDef::new(name, vec![], name, run)
}

fn open_pv() -> SharedPV {
    let id = "epics:nt/NTScalar:1.0";
    let desc = FieldDesc::Structure {
        struct_id: id.into(),
        fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
    };
    let mut value = PvStructure::new(id);
    (value.fields).push(("value".into(), PvField::Scalar(ScalarValue::Double(1.0))));
    let pv = SharedPV::new();
    pv.open(desc, PvField::Structure(value)).expect("open");
    pv
}

/// Ask the server at `udp_port` for [`ADDED`], the reply to come to `socket`.
fn search(socket: &UdpSocket, udp_port: u16) {
    let mut body = Vec::new();
    body.put_u32(1, ORDER);
    body.extend_from_slice(&[0; 4 + 16]);
    body.put_u16(socket.local_addr().unwrap().port(), ORDER);
    body.put_u8(1);
    encode_string_into("tcp", ORDER, &mut body);
    body.put_u16(1, ORDER);
    body.put_u32(1, ORDER);
    encode_string_into(ADDED, ORDER, &mut body);
    let mut frame = Vec::new();
    PvaHeader::application(false, ORDER, Command::Search.code(), body.len() as u32)
        .write_into(&mut frame);
    frame.extend_from_slice(&body);
    socket
        .send_to(&frame, (Ipv4Addr::LOCALHOST, udp_port))
        .unwrap();
}

fn udp_socket() -> UdpSocket {
    let socket = UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
    socket.set_nonblocking(true).unwrap();
    socket
}

/// The TCP port the server at `udp_port` answers a search for [`ADDED`] with.
async fn answered_port(udp_port: u16) -> u16 {
    let socket = udp_socket();
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
    let mut frame = [0; 2048];
    loop {
        search(&socket, udp_port);
        task::sleep(Duration::from_millis(20)).await;
        match socket.recv(&mut frame) {
            Ok(n) => {
                let (frame, _) = try_parse_frame(&frame[..n]).unwrap().unwrap();
                let reply = decode_search_response(&frame).unwrap();
                assert!(reply.found);
                return reply.server_addr.port();
            }
            Err(e) => assert!(Instant::now() < deadline, "no answer: {e}"),
        }
    }
}

/// The port of the server the runner started.
async fn served_port() -> u16 {
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
    loop {
        if let Some(server) = pvxs_report() {
            return server.bound_tcp_port();
        }
        assert!(Instant::now() < deadline, "the server did not start");
        task::sleep(Duration::from_millis(10)).await;
    }
}

/// The server moves to the script's ports with the PV the script added.
/// Until then it held others, where it took no client and answered no search.
#[epics_macros_rs::epics_test]
async fn ports_in_the_script_move_the_server() {
    if own_process::rerun_with_env(&PVAS_ENV) {
        return;
    }
    let (tcp, udp) = (HeldPort::tcp(), HeldPort::udp());
    let early = Arc::new(Mutex::new(None));
    let probe = early.clone();
    let app = IocApplication::new()
        .register_startup_command(command("addPv", || pvxs_add_pv(ADDED, open_pv()).unwrap()))
        .register_startup_command(command("probe", move || {
            let server = pvxs_report().expect("the registrar's server");
            let client =
                TcpStream::connect((Ipv4Addr::LOCALHOST, server.bound_tcp_port())).unwrap();
            // macOS refuses the option once the server has reset the connection.
            client.set_read_timeout(Some(FACT_BUDGET)).unwrap();
            let searcher = udp_socket();
            search(&searcher, server.report().udp_port);
            *probe.lock().unwrap() = Some((client, searcher));
        }));
    let script = [
        "addPv".into(),
        "probe".into(),
        set("EPICS_PVAS_SERVER_PORT", tcp.port),
        set("EPICS_PVAS_BROADCAST_PORT", udp.port),
    ];
    let (tcp, udp) = (tcp.port, udp.port);
    after(app, &script, move |mut config| async move {
        // The sockets both were sent to are closed, so what they had to say
        // has arrived.
        let (mut client, searcher) = early.lock().unwrap().take().unwrap();
        let mut said = [0; 64];
        match client.read(&mut said) {
            Ok(0) => {}
            Err(e) if e.kind() == std::io::ErrorKind::ConnectionReset => {}
            other => panic!("the port the server left spoke: {other:?} {said:?}"),
        }
        let answer = searcher.recv(&mut said).map_err(|e| e.kind());
        assert_eq!(answer, Err(std::io::ErrorKind::WouldBlock));

        let was = port_of(EARLY).expect("the script sees a port");
        assert_ne!(was, tcp);
        assert!(TcpStream::connect((Ipv4Addr::LOCALHOST, was)).is_err());
        for name in ["PVXS_SERVER_PORT", "PVAS_SERVER_PORT"] {
            assert_eq!(port_of(name), Some(tcp), "{name}");
        }
        let said = pvxs_report().unwrap().pvxs_config().to_string();
        for (name, port) in [("SERVER", tcp), ("BROADCAST", udp)] {
            let line = format!("EPICS_PVAS_{name}_PORT={port}\n");
            assert!(said.contains(&line), "{line}{said}");
        }

        let server = PvaServer::from_parts(config.db, None, None, None)
            .bound_at_registrar(&mut config.servers);
        tokio::select! {
            ended = server.run() => panic!("the server ended: {ended:?}"),
            port = answered_port(udp) => assert_eq!(port, tcp),
        }
    })
    .await;
}

/// The wildcard and the loopback address cannot both listen on one port, so
/// the old socket closes first; else the server would fall back to another.
#[epics_macros_rs::epics_test]
async fn an_interface_in_the_script_keeps_the_port() {
    if own_process::rerun_with_env(&PVAS_ENV) {
        return;
    }
    let held = HeldPort::tcp_for_wildcard();
    let port = held.port;
    env::set("EPICS_PVAS_INTF_ADDR_LIST", "0.0.0.0");
    env::set("EPICS_PVAS_SERVER_PORT", port.to_string());
    let bound = bound_after(&[set("EPICS_PVAS_INTF_ADDR_LIST", "127.0.0.1")]).await;
    assert_eq!((port_of(EARLY), bound), (Some(port), port));
    let said = pvxs_report().unwrap().pvxs_config().to_string();
    assert!(
        said.contains("EPICS_PVAS_INTF_ADDR_LIST=127.0.0.1\n"),
        "{said}"
    );
}

#[epics_macros_rs::epics_test]
async fn a_port_in_the_script_that_is_taken_falls_back() {
    if own_process::rerun_with_env(&PVAS_ENV) {
        return;
    }
    let taken = HeldPort::listening_tcp();
    let bound = bound_after(&[set("EPICS_PVAS_SERVER_PORT", taken.port)]).await;
    assert_ne!(bound, taken.port);
}

#[epics_macros_rs::epics_test]
async fn address_lists_in_the_script_reach_the_server() {
    if own_process::rerun_with_env(&PVAS_ENV) {
        return;
    }
    let lists = [
        ("EPICS_PVAS_BEACON_ADDR_LIST", "127.0.0.1:7001"),
        ("EPICS_PVAS_IGNORE_ADDR_LIST", "127.0.0.9:7002"),
    ];
    bound_after(&lists.map(|(name, value)| set(name, value))).await;
    let said = pvxs_report().unwrap().pvxs_config().to_string();
    for (name, value) in lists {
        assert!(
            said.contains(&format!("{name}={value}\n")),
            "{name}: {said}"
        );
    }
}

/// Another ephemeral port would tell a second bind from the first.
#[epics_macros_rs::epics_test]
async fn settings_said_again_leave_the_server_bound() {
    if own_process::rerun_with_env(&PVAS_ENV) {
        return;
    }
    let script = [
        set("EPICS_PVAS_SERVER_PORT", 0),
        set("EPICS_PVAS_BEACON_PERIOD", 15),
        set("EPICS_PVA_NAME_SERVERS", "127.0.0.1:7003"),
    ];
    let bound = bound_after(&script).await;
    assert_eq!(port_of(EARLY), Some(bound));
}

/// As a held search port does at the registrar
/// (`a_held_search_port_leaves_the_ioc_without_pvaccess`).
#[epics_macros_rs::epics_test]
async fn a_search_port_in_the_script_that_is_taken_leaves_no_pvaccess() {
    if !own_process::is_child() {
        let mut ioc = own_process::Child::of_this_test();
        for (name, value) in PVAS_ENV {
            match value {
                Some(value) => ioc.command().env(name, value),
                None => ioc.command().env_remove(name),
            };
        }
        let ioc = ioc.output();
        let said = String::from_utf8_lossy(&ioc.stderr);
        assert!(ioc.status.success(), "{said}");
        let held = |what: &str| {
            let text = format!("{what} (os error ");
            held_texts().iter().any(|held| held.starts_with(&text))
        };
        let lines = said
            .lines()
            .filter_map(|line| line.strip_prefix("Error in pvxsBaseRegistrar : "));
        assert_eq!(lines.filter(|what| held(what)).count(), 1, "{said}");
        return;
    }
    let taken = HeldPort::closed_udp();
    let script = [set("EPICS_PVAS_BROADCAST_PORT", taken.port)];
    after(IocApplication::new(), &script, |mut config| async move {
        let was = port_of(EARLY).expect("the script sees a port");
        assert!(TcpStream::connect((Ipv4Addr::LOCALHOST, was)).is_err());
        for name in ["PVXS_SERVER_PORT", "PVAS_SERVER_PORT"] {
            assert_eq!(port_of(name), None, "{name}");
        }
        assert!(pvxs_report().is_none());
        assert_eq!(db_servers(), Vec::<String>::new());
        let server = PvaServer::from_parts(config.db, None, None, None)
            .bound_at_registrar(&mut config.servers);
        // A server that bound for itself would fail here, on the taken port.
        assert!(futures_util::poll!(std::pin::pin!(server.run())).is_pending());
        assert!(pvxs_report().is_none());
    })
    .await;
}

#[epics_macros_rs::epics_test]
async fn a_free_search_port_in_the_script_brings_pvaccess() {
    if own_process::rerun_with_env(&PVAS_ENV) {
        return;
    }
    let (taken, free) = (HeldPort::closed_udp(), HeldPort::udp());
    env::set("EPICS_PVAS_BROADCAST_PORT", taken.port.to_string());
    bound_after(&[set("EPICS_PVAS_BROADCAST_PORT", free.port)]).await;
    assert_eq!(env::get_lossy(EARLY).as_deref(), Some(""));
    assert_eq!(pvxs_report().unwrap().report().udp_port, free.port);
}

/// Whether `pvxs.sock` logs at debug once `script` ran and `iocInit` after it.
async fn debugs_after(script: &[String]) -> bool {
    for (name, value) in PVAS_ENV {
        env::set(name, value.unwrap_or_default());
    }
    assert!(!pvxs_log::enabled(pvxs_log::SOCK, Level::Debug));
    bound_after(script).await;
    pvxs_log::enabled(pvxs_log::SOCK, Level::Debug)
}

fn log_config(level: &str) -> String {
    format!("pvxs_log_config \"pvxs.sock={level}\"")
}

#[epics_macros_rs::epics_test]
async fn pvxs_log_in_the_script_reaches_the_loggers() {
    if own_process::rerun_with_env(&[("PVXS_LOG", None::<&str>)]) {
        return;
    }
    assert!(debugs_after(&[set("PVXS_LOG", "pvxs.sock=DEBUG")]).await);
}

#[epics_macros_rs::epics_test]
async fn a_log_command_wins_over_the_pvxs_log_above_it() {
    if own_process::rerun_with_env(&[("PVXS_LOG", None::<&str>)]) {
        return;
    }
    let script = [set("PVXS_LOG", "pvxs.sock=ERR"), log_config("DEBUG")];
    assert!(debugs_after(&script).await);
}

#[epics_macros_rs::epics_test]
async fn pvxs_log_clear_ends_the_pvxs_log_above_it() {
    if own_process::rerun_with_env(&[("PVXS_LOG", None::<&str>)]) {
        return;
    }
    let script = [set("PVXS_LOG", "pvxs.sock=DEBUG"), "pvxs_log_clear".into()];
    assert!(!debugs_after(&script).await);
}

#[epics_macros_rs::epics_test]
async fn pvxs_log_wins_over_a_log_command_above_it() {
    if own_process::rerun_with_env(&[("PVXS_LOG", None::<&str>)]) {
        return;
    }
    let script = [log_config("ERR"), set("PVXS_LOG", "pvxs.sock=DEBUG")];
    assert!(debugs_after(&script).await);
}

#[epics_macros_rs::epics_test]
async fn a_port_given_in_code_outlives_the_script() {
    if own_process::rerun_with_env(&PVAS_ENV) {
        return;
    }
    let (coded, scripted) = (HeldPort::tcp(), HeldPort::tcp());
    let (port, script) = (coded.port, set("EPICS_PVAS_SERVER_PORT", scripted.port));
    IocApplication::new()
        .port(0)
        .startup_line(&script)
        .startup_line("iocInit")
        .run(move |config| async move {
            let server = PvaServer::from_parts(config.db, Some(port), None, None);
            tokio::select! {
                ended = server.run() => panic!("the server ended: {ended:?}"),
                served = served_port() => assert_eq!(served, port),
            }
            Ok(())
        })
        .await
        .expect("the IOC runs");
}
