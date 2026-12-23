//! C's save_restore task belongs to the IOC (save_restore.c:782-1260), so
//! autosave saves while a `run*` call lasts, whether or not its server could
//! bind, and saves nothing after it.
#![cfg(unix)]

use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::Stdio;
use std::sync::Arc;
use std::time::{Duration, Instant};

use epics_base_rs::server::autosave::backup::BackupConfig;
use epics_base_rs::server::autosave::manager::AutosaveManager;
use epics_base_rs::server::autosave::{AutosaveBuilder, SaveSetConfig, SaveStrategy};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::iocsh::IocShell;
use epics_base_rs::server::iocsh::registry::{
    ArgValue, CommandContext, CommandDef, CommandOutcome,
};
use epics_base_rs::server::records::ao::AoRecord;
use epics_base_rs::types::EpicsValue;
use epics_pva_rs::server::PvaServer;

const RUNNER: &str = "AUTOSAVE_RUNS_CHILD_RUNNER";

const INITIAL: f64 = 1.0;
const AFTER_THE_RUN: f64 = -1.0;

/// `X`, saved to a file on each of its monitor events.
struct Ioc {
    db: Arc<PvDatabase>,
    autosave: Arc<AutosaveManager>,
    file: PathBuf,
}

impl Ioc {
    async fn new(dir: &Path) -> Self {
        let db = Arc::new(PvDatabase::new());
        db.add_record("X", Box::new(AoRecord::new(INITIAL)))
            .await
            .unwrap();
        let file = dir.join("x.sav");
        let set = SaveSetConfig {
            name: "x".into(),
            save_path: file.clone(),
            request_file: None,
            request_pvs: vec!["X".into()],
            backup: BackupConfig::default(),
            macros: Default::default(),
            macro_string: None,
            search_paths: Vec::new(),
        };
        let method = SaveStrategy::Triggered {
            trigger_pv: "X".into(),
        };
        Self {
            db,
            autosave: Arc::new(AutosaveBuilder::new().add_set(set, method).build().await),
            file,
        }
    }

    fn server(&self) -> PvaServer {
        PvaServer::from_parts(self.db.clone(), Some(0), None, Some(self.autosave.clone()))
    }

    /// A put after the call that ran autosave ended is not saved, and its
    /// task goes.
    async fn saves_no_more(self) {
        put(&self.db, AFTER_THE_RUN).await;
        let late = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        // The task's thread holds the manager until it ends.
        while Arc::strong_count(&self.autosave) > 1 {
            assert_ne!(saved(&self.file), Some(AFTER_THE_RUN));
            assert!(Instant::now() < late, "the save task never ended");
            epics_base_rs::runtime::task::sleep(Duration::from_millis(20)).await;
        }
        assert_ne!(saved(&self.file), Some(AFTER_THE_RUN));
    }
}

/// As a client's put, whose monitor event triggers the save.
async fn put(db: &PvDatabase, value: f64) {
    db.put_record_field_from_ca("X", "VAL", EpicsValue::Double(value))
        .await
        .unwrap();
}

/// The value of `X` in the save file.
fn saved(file: &Path) -> Option<f64> {
    let text = std::fs::read_to_string(file).ok()?;
    text.lines()
        .find_map(|l| l.strip_prefix("X ")?.parse().ok())
}

/// `putUntilSaved`: puts `X` to one new value after another, as the task
/// drops an event that comes while it writes the file, until one is saved.
fn put_until_saved(shell: &IocShell, file: PathBuf) {
    shell.register(CommandDef::new(
        "putUntilSaved",
        vec![],
        "putUntilSaved",
        move |_: &[ArgValue], ctx: &CommandContext| {
            let late = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            let mut value = INITIAL;
            while saved(&file).is_none_or(|v| v <= INITIAL) {
                if Instant::now() > late {
                    println!("X was not saved while the shell ran");
                    return Ok(CommandOutcome::Continue);
                }
                value += 1.0;
                ctx.block_on(put(ctx.db(), value));
                std::thread::sleep(Duration::from_millis(20));
            }
            println!("X was saved while the shell ran");
            Ok(CommandOutcome::Continue)
        },
    ));
}

/// The child half; a no-op but in the child.
#[test]
fn ioc_child() {
    if !own_process::is_child() {
        return;
    }
    let runner = std::env::var(RUNNER).expect(RUNNER);
    epics_base_rs::runtime::task::test_block_on(async move {
        let dir = tempfile::tempdir().unwrap();
        let ioc = Ioc::new(dir.path()).await;
        let (server, file) = (ioc.server(), ioc.file.clone());
        match runner.as_str() {
            "run_with_shell" => {
                server
                    .run_with_shell(|shell| put_until_saved(shell, file))
                    .await
            }
            "run_with_source_and_shell" => {
                let source = epics_pva_rs::server::PvDatabaseSource::new(ioc.db.clone());
                server
                    .run_with_source_and_shell(Arc::new(source), |shell| {
                        put_until_saved(shell, file)
                    })
                    .await
            }
            other => panic!("{RUNNER}={other}"),
        }
        .expect("the shell ends well");
        ioc.saves_no_more().await;
    });
}

/// What an IOC of `runner` on the interface `intf` prints, its shell told
/// [`put_until_saved`]'s command.
fn console(runner: &str, intf: &str) -> String {
    let mut ioc = own_process::Child::new("autosave_runs_as_long_as_the_shell::ioc_child");
    ioc.command()
        .env(RUNNER, runner)
        .env("EPICS_PVAS_INTF_ADDR_LIST", intf)
        .env("EPICS_PVAS_BROADCAST_PORT", "0")
        .env("EPICS_PVAS_AUTO_BEACON_ADDR_LIST", "NO")
        .env("EPICS_PVAS_BEACON_ADDR_LIST", "")
        .stdin(Stdio::piped());
    let mut child = ioc.spawn();
    let mut stdin = child.process().stdin.take().unwrap();
    let _ = stdin.write_all(b"putUntilSaved\n");
    drop(stdin);
    let out = child.wait_with_output();
    let console = format!(
        "{}{}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );
    assert!(out.status.success(), "{console}");
    console
}

const SAVED: &str = "X was saved while the shell ran";
const NO_SERVER: &str = "Error in pvxsBaseRegistrar : ";

#[test]
fn a_shell_beside_a_server_that_cannot_bind_keeps_autosave() {
    for runner in ["run_with_shell", "run_with_source_and_shell"] {
        // TEST-NET-1, on no interface.
        let console = console(runner, "192.0.2.1");
        assert!(console.contains(NO_SERVER), "{runner} bound\n{console}");
        assert!(console.contains(SAVED), "{runner}\n{console}");
    }
}

#[test]
fn autosave_ends_with_the_shell() {
    for runner in ["run_with_shell", "run_with_source_and_shell"] {
        let console = console(runner, "127.0.0.1");
        assert!(!console.contains(NO_SERVER), "{runner}\n{console}");
        assert!(console.contains(SAVED), "{runner}\n{console}");
    }
}

#[epics_macros_rs::epics_test]
async fn autosave_ends_with_a_cancelled_run() {
    if own_process::rerun_with_env(&[
        ("EPICS_PVAS_INTF_ADDR_LIST", Some("127.0.0.1")),
        ("EPICS_PVAS_AUTO_BEACON_ADDR_LIST", Some("NO")),
        ("EPICS_PVAS_BEACON_ADDR_LIST", Some("")),
    ]) {
        return;
    }
    let dir = tempfile::tempdir().unwrap();
    let ioc = Ioc::new(dir.path()).await;
    let (server, file) = (ioc.server(), &ioc.file);
    tokio::select! {
        ended = server.run() => panic!("the server ended: {ended:?}"),
        () = async {
            while saved(file).is_none() {
                epics_base_rs::runtime::task::sleep(Duration::from_millis(20)).await;
            }
        } => {}
    }
    drop(server);
    ioc.saves_no_more().await;
}
