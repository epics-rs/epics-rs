//! ACF hot reload test — server keeps running, ACF file is rewritten,
//! reload_acf() picks up the change without restart.

#![cfg(tokio_backend)]

use epics_base_rs::server::access_security::{AccessLevel, parse_acf, set_as_check_client_ip};
use epics_base_rs::server::database::PvDatabase;
use epics_ca_rs::server::CaServer;
use std::sync::Arc;
use std::time::Duration;
use tokio::io::{AsyncReadExt, AsyncWriteExt};

#[tokio::test(flavor = "multi_thread")]
async fn reload_acf_swaps_in_new_rules() {
    let dir = tempfile::tempdir().expect("temp");
    let acf_path = dir.path().join("test.acf");

    // Initial ACF — DEFAULT group denies write.
    std::fs::write(&acf_path, "ASG(DEFAULT) { RULE(1, READ) }").expect("write acf v1");

    let server = CaServer::builder()
        .port(0)
        .pv("HOT:VAL", epics_base_rs::types::EpicsValue::Long(0))
        .acf_file(acf_path.to_str().unwrap())
        .expect("acf v1")
        .build()
        .await
        .expect("build");

    // Source path was captured.
    assert_eq!(
        server.acf_source_path().as_deref(),
        Some(acf_path.to_str().unwrap())
    );

    // Rewrite the file with a permissive policy.
    std::fs::write(&acf_path, "ASG(DEFAULT) { RULE(1, WRITE) }").expect("write acf v2");

    // reload_acf must succeed and not panic.
    server.reload_acf().await.expect("reload");

    // No source path → reload_acf_from must work but reload_acf would
    // fail on a server constructed without acf_file.
    let bare = CaServer::from_parts(server.database().clone(), 0, None, None, None)
        .await
        .expect("build bare server");
    assert!(bare.reload_acf().await.is_err());
    assert!(
        bare.reload_acf_from(acf_path.to_str().unwrap())
            .await
            .is_ok()
    );

    // Now this server's source path is set.
    assert!(bare.acf_source_path().is_some());

    // Don't actually run the server here — we only care about the
    // reload mechanics. End the test before tempdir drops.
    drop(dir);
    tokio::time::sleep(Duration::from_millis(10)).await;
}

/// C `asInit` returns only once `asCaStart` has the inputs' first readings
/// (`asCaTaskWait`), so a check right after a reload sees them.
#[tokio::test(flavor = "multi_thread")]
async fn reload_acf_from_returns_with_the_first_readings_in_place() {
    let db = Arc::new(PvDatabase::new());
    db.add_record(
        "rv",
        Box::new(epics_base_rs::server::records::ai::AiRecord::new(5.0)),
    )
    .await
    .unwrap();
    db.put_record_field_from_ca("rv", "VAL", epics_base_rs::types::EpicsValue::Double(5.0))
        .await
        .unwrap();
    let dir = tempfile::tempdir().expect("temp");
    let path = dir.path().join("x.acf");
    std::fs::write(
        &path,
        r#"ASG(DEFAULT) { INPA(rv) RULE(1,READ) { CALC("A>1") } }"#,
    )
    .unwrap();
    epics_base_rs::server::access_security::serve_acf(&db, None);
    let server = CaServer::from_parts(db.clone(), 0, None, None, None)
        .await
        .expect("build");
    // Hold `rv`'s lock across the reload: the first reading is in place at
    // the assert only if the reload waited for the watcher to take it.
    let (locked, held) = std::sync::mpsc::channel();
    let rec = db.get_record("rv").unwrap();
    let holder = std::thread::spawn(move || {
        let _guard = rec.write();
        locked.send(()).unwrap();
        std::thread::sleep(std::time::Duration::from_millis(200));
    });
    held.recv().unwrap();
    server
        .reload_acf_from(path.to_str().unwrap())
        .await
        .unwrap();
    assert_eq!(
        db.acf().load_full().unwrap().asg[b"DEFAULT".as_slice()].inp_bad(),
        0
    );
    holder.join().unwrap();
}

const LOOSE: &str = "ASG(DEFAULT) { RULE(1, WRITE) }";
const STRICT: &str = "HAG(h) { localhost } ASG(DEFAULT) { RULE(1, READ) { HAG(h) } }";

/// A running server given a file with [`LOOSE`], and a second file with
/// [`STRICT`].
struct Reloading {
    server: Arc<CaServer>,
    strict: std::path::PathBuf,
    admin: u16,
    _dir: tempfile::TempDir,
    _running: tokio::task::JoinSet<()>,
}

impl Reloading {
    async fn start(admin: u16) -> Self {
        let dir = tempfile::tempdir().unwrap();
        let (loose, strict) = (dir.path().join("loose.acf"), dir.path().join("strict.acf"));
        std::fs::write(&loose, LOOSE).unwrap();
        std::fs::write(&strict, STRICT).unwrap();
        let server = CaServer::builder()
            .port(0)
            .tcp_port(0)
            .acf_file(loose.to_str().unwrap())
            .unwrap()
            .with_introspection(([127, 0, 0, 1], admin).into())
            .build()
            .await
            .unwrap();
        let server = Arc::new(server);
        let mut running = tokio::task::JoinSet::new();
        let run = server.clone();
        running.spawn(async move {
            let _ = run.run().await;
        });
        Self {
            server,
            strict,
            admin,
            _dir: dir,
            _running: running,
        }
    }

    fn granted(&self) -> AccessLevel {
        let policy = self.server.database().acf().load_full().unwrap();
        policy.check_access("DEFAULT", "127.0.0.1", "user")
    }

    async fn post_reload(&self) -> String {
        post_reload(self.admin).await
    }
}

/// The status line of POST /reload-acf, once the endpoint listens.
async fn post_reload(admin: u16) -> String {
    let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    let mut http = loop {
        match tokio::net::TcpStream::connect(("127.0.0.1", admin)).await {
            Ok(http) => break http,
            Err(e) => assert!(std::time::Instant::now() < deadline, "{e}"),
        }
        tokio::time::sleep(Duration::from_millis(5)).await;
    };
    http.write_all(b"POST /reload-acf HTTP/1.1\r\nContent-Length: 0\r\n\r\n")
        .await
        .unwrap();
    let mut reply = String::new();
    http.read_to_string(&mut reply).await.unwrap();
    reply.lines().next().unwrap().to_owned()
}

fn admin_port() -> Option<u16> {
    named_port::rerun_holding_ports([named_port::HeldPort::tcp], |_| {
        vec![("EPICS_RS_HAG_DNS_REFRESH_SECS", "1".to_string())]
    })
    .map(|[port]| port)
}

#[epics_macros_rs::epics_test]
async fn a_posted_reload_reads_the_file_loaded_last() {
    let Some(admin) = admin_port() else { return };
    let ioc = Reloading::start(admin).await;
    assert_eq!(ioc.granted(), AccessLevel::ReadWrite);
    let strict = ioc.strict.to_str().unwrap();
    ioc.server.reload_acf_from(strict).await.unwrap();

    let status = ioc.post_reload().await;
    assert!(status.contains("200"), "{status}");
    assert_eq!(ioc.server.acf_source_path().as_deref(), Some(strict));
    let policy = ioc.server.database().acf().load_full().unwrap();
    assert_eq!(
        policy.check_access("DEFAULT", "localhost", "user"),
        AccessLevel::Read
    );
}

/// `asInit` and another server write the same cell: a file they replaced is
/// not one to go back to.
#[epics_macros_rs::epics_test]
async fn a_reload_does_not_bring_back_a_file_that_was_replaced() {
    let Some(admin) = admin_port() else { return };
    let ioc = Reloading::start(admin).await;
    let own = ioc.server.acf_source_path().unwrap();
    let policy = ioc.server.database().acf();
    policy.store(Some(Arc::new(parse_acf("ASG(DEFAULT)").unwrap())));

    assert_eq!(ioc.server.acf_source_path(), None);
    assert!(ioc.server.reload_acf().await.is_err());
    let status = ioc.post_reload().await;
    assert!(status.contains("500"), "{status}");
    assert_eq!(ioc.granted(), AccessLevel::NoAccess);

    ioc.server.reload_acf_from(&own).await.unwrap();
    ioc.server.reload_acf().await.unwrap();
    assert_eq!(ioc.granted(), AccessLevel::ReadWrite);
}

/// `localhost` was stored as a name; the refresh stores its address, in the
/// policy in force.
#[epics_macros_rs::epics_test]
async fn a_hag_refresh_is_of_the_policy_in_force() {
    let Some(admin) = admin_port() else { return };
    let ioc = Reloading::start(admin).await;
    let strict = ioc.strict.to_str().unwrap();
    ioc.server.reload_acf_from(strict).await.unwrap();
    assert_eq!(ioc.granted(), AccessLevel::NoAccess);

    set_as_check_client_ip(true);
    let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while ioc.granted() == AccessLevel::NoAccess {
        assert!(std::time::Instant::now() < deadline, "no refresh came");
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    assert_eq!(ioc.granted(), AccessLevel::Read);
    assert_eq!(ioc.server.acf_source_path().as_deref(), Some(strict));
}

#[epics_macros_rs::epics_test]
async fn a_policy_given_after_a_file_has_no_file() {
    let file = tempfile::NamedTempFile::new().unwrap();
    std::fs::write(file.path(), LOOSE).unwrap();
    let server = CaServer::builder()
        .port(0)
        .tcp_port(0)
        .acf_file(file.path().to_str().unwrap())
        .unwrap()
        .acf(parse_acf(STRICT).unwrap())
        .build()
        .await
        .unwrap();
    assert_eq!(server.acf_source_path(), None);
}

/// The file of a policy the startup script loaded is the one `asSetFilename`
/// named, and `asInit` is what reads it.
#[epics_macros_rs::epics_test]
async fn a_posted_reload_reads_the_file_of_the_startup_script() {
    let Some([port, admin]) = named_port::rerun_holding_ports(
        [named_port::HeldPort::tcp_and_udp, named_port::HeldPort::tcp],
        |[port, _]| own_process::ca_search([port]),
    ) else {
        return;
    };
    let dir = tempfile::tempdir().unwrap();
    let (acf, db) = (dir.path().join("ioc.acf"), dir.path().join("ioc.db"));
    std::fs::write(&acf, "ASG(DEFAULT) { RULE(1, READ) }").unwrap();
    std::fs::write(&db, "record(ai, \"ACF:AI\") {}\n").unwrap();
    let (console, writer) = std::io::pipe().unwrap();
    let mut command = own_process::command(env!("CARGO_BIN_EXE_softioc-rs"));
    command
        .arg("-a")
        .arg(&acf)
        .arg("-d")
        .arg(&db)
        .env("EPICS_CA_SERVER_PORT", port.to_string())
        .env("EPICS_CAS_INTROSPECTION_ADDR", format!("127.0.0.1:{admin}"))
        // Held open: at EOF the shell ends and the IOC exits.
        .stdin(std::process::Stdio::piped())
        .stdout(writer.try_clone().unwrap())
        .stderr(writer);
    let _ioc = Killed(command.spawn().expect("spawn softioc-rs"));
    drop(command);
    let mut console = std::io::BufRead::lines(std::io::BufReader::new(console));
    let up = console
        .by_ref()
        .map_while(Result::ok)
        .any(|line| line.contains("iocRun: All initialization complete"));
    assert!(up, "softioc-rs ended before iocRun");
    let mut client = raw_ca::connect_and_handshake(([127, 0, 0, 1], port).into());
    raw_ca::create_channel(&mut client, 1, "ACF:AI");

    std::fs::write(&acf, "ASG(DEFAULT) { RULE(1, WRIT").unwrap();
    let status = post_reload(admin).await;
    assert!(status.contains("500"), "{status}");
    std::fs::write(&acf, "ASG(DEFAULT) { RULE(1, WRITE) }").unwrap();
    let status = post_reload(admin).await;
    assert!(status.contains("200"), "{status}");
    let rights = client.expect(
        epics_ca_rs::protocol::CA_PROTO_ACCESS_RIGHTS,
        "the rights of the reloaded policy",
    );
    assert_eq!(rights[12..16], 3u32.to_be_bytes(), "read and write");
}

struct Killed(std::process::Child);

impl Drop for Killed {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}
