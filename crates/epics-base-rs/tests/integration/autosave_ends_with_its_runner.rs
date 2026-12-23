//! Autosave runs exactly as long as the IOC's protocol runner. That a save
//! under way is finished first is tested on processes that end, in
//! epics-ca-rs's `ca_signal_exit::with_a_save_under_way`.

use std::cell::Cell;
use std::collections::HashMap;
use std::future::pending;
use std::path::Path;
use std::sync::Arc;
use std::time::{Duration, Instant};

use epics_base_rs::runtime::exit;
use epics_base_rs::runtime::task::sleep;
use epics_base_rs::server::autosave::backup::BackupConfig;
use epics_base_rs::server::autosave::{
    AutosaveBuilder, AutosaveManager, SaveSetConfig, SaveStrategy, with_autosave,
};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::records::ao::AoRecord;
use epics_base_rs::types::EpicsValue;

const PV: &str = "X";

fn set_in(dir: &Path) -> (SaveSetConfig, SaveStrategy) {
    let set = SaveSetConfig {
        name: "x".into(),
        save_path: dir.join("x.sav"),
        request_file: None,
        request_pvs: vec![PV.into()],
        backup: BackupConfig::default(),
        macros: HashMap::new(),
        macro_string: None,
        search_paths: Vec::new(),
    };
    let min_interval = Duration::from_millis(20);
    (set, SaveStrategy::OnChange { min_interval })
}

async fn database() -> Arc<PvDatabase> {
    let db = Arc::new(PvDatabase::new());
    db.add_record(PV, Box::new(AoRecord::new(0.0)))
        .await
        .unwrap();
    db
}

async fn manager(dir: &Path) -> Arc<AutosaveManager> {
    let (set, method) = set_in(dir);
    Arc::new(AutosaveBuilder::new().add_set(set, method).build().await)
}

async fn put(db: &PvDatabase, value: f64) {
    db.put_pv(PV, EpicsValue::Double(value)).await.unwrap();
}

fn saved(dir: &Path, value: f64) -> bool {
    let text = std::fs::read_to_string(dir.join("x.sav")).unwrap_or_default();
    text.lines().any(|line| line == format!("{PV} {value}"))
}

async fn until(what: &str, mut done: impl FnMut() -> bool) {
    let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while !done() {
        assert!(Instant::now() < deadline, "never {what}");
        sleep(Duration::from_millis(5)).await;
    }
}

/// The save task holds its manager until it ends.
fn task_ended(manager: &Arc<AutosaveManager>) -> bool {
    Arc::strong_count(manager) == 1
}

/// Runs until `value` is saved.
async fn save_one(db: &PvDatabase, dir: &Path, value: f64) {
    put(db, value).await;
    until("saved", || saved(dir, value)).await;
}

#[epics_macros_rs::epics_test]
async fn no_save_follows_a_runner_that_ended() {
    let dir = tempfile::tempdir().unwrap();
    let (db, manager) = (database().await, manager(dir.path()).await);
    let runner = async {
        save_one(&db, dir.path(), 1.0).await;
        "the runner's own"
    };
    let ended = with_autosave(&db, Some(manager.clone()), None, runner).await;
    assert_eq!(ended, "the runner's own");

    put(&db, 2.0).await;
    until("ended", || task_ended(&manager)).await;
    assert!(saved(dir.path(), 1.0), "saved after the runner ended");
}

#[epics_macros_rs::epics_test]
async fn a_dropped_runner_ends_the_task() {
    let dir = tempfile::tempdir().unwrap();
    let (db, manager) = (database().await, manager(dir.path()).await);
    {
        let run = with_autosave(&db, Some(manager.clone()), None, pending::<()>());
        tokio::select! {
            _ = run => unreachable!("the runner never ends"),
            () = save_one(&db, dir.path(), 1.0) => {}
        }
    }
    put(&db, 2.0).await;
    until("ended", || task_ended(&manager)).await;
    assert!(saved(dir.path(), 1.0), "saved after the runner was dropped");
}

#[epics_macros_rs::epics_test]
async fn a_configured_set_is_saved_while_the_runner_runs() {
    let dir = tempfile::tempdir().unwrap();
    let db = database().await;
    let config = Some(set_in(dir.path()));
    with_autosave(&db, None, config, save_one(&db, dir.path(), 1.0)).await;
}

#[epics_macros_rs::epics_test]
async fn without_a_set_the_runner_runs_alone() {
    let db = database().await;
    assert_eq!(with_autosave(&db, None, None, async { 7 }).await, 7);
}

/// The process ends with the runner still going, from a thread whose runtime
/// has no other.
#[epics_macros_rs::epics_test]
async fn the_exit_callbacks_end_the_task() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let dir = tempfile::tempdir().unwrap();
    let (db, manager) = (database().await, manager(dir.path()).await);
    let run = with_autosave(&db, Some(manager.clone()), None, pending::<()>());
    let mut run = std::pin::pin!(run);
    tokio::select! {
        _ = &mut run => unreachable!("the runner never ends"),
        () = save_one(&db, dir.path(), 1.0) => {}
    }
    exit::call_at_exits();
    until("ended", || task_ended(&manager)).await;
}

/// The runner has ended and its wait for the save is not polled any more.
#[epics_macros_rs::epics_test]
async fn the_exit_callbacks_join_the_wait_of_an_ended_runner() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let dir = tempfile::tempdir().unwrap();
    let db = database().await;
    let (set, _) = set_in(dir.path());
    // Owes a save from its first pass on, which `saving` holds up.
    let trigger_pv = PV.into();
    let builder = AutosaveBuilder::new().add_set(set, SaveStrategy::Triggered { trigger_pv });
    let manager = Arc::new(builder.build().await);
    let (set, lock) = manager.sets()[0].clone();
    let saving = lock.lock_owned().await;

    let runner_ended = Cell::new(false);
    let runner = async {
        until("begun", || set.list_status().text == "Enabling list...").await;
        runner_ended.set(true);
    };
    let mut run = std::pin::pin!(with_autosave(&db, Some(manager), None, runner));
    tokio::select! {
        biased;
        () = &mut run => unreachable!("the save has not ended"),
        () = until("ended", || runner_ended.get()) => {}
    }

    let held = Duration::from_millis(100);
    let exiting = Instant::now();
    std::thread::spawn(move || {
        // not-a-wait: how long the save takes to end.
        std::thread::sleep(held);
        drop(saving);
    });
    exit::call_at_exits();
    let waited = exiting.elapsed();
    assert!(
        held <= waited && waited < Duration::from_secs(10),
        "{waited:?}"
    );
    run.await;
}

/// `IocRunConfig::run_shell`, the exec runners' tail.
#[cfg(unix)]
mod run_shell {
    use super::*;

    use epics_base_rs::server::ioc_app::IocApplication;

    /// An IOC whose prompt reads `stdin`, ended by `end` once it has saved.
    async fn shell_of(stdin: &impl std::os::fd::AsFd, dir: &Path, end: End) {
        let _stdin = own_process::FdRedirect::new(0, stdin);
        let dir = dir.to_path_buf();
        IocApplication::new()
            .port(0)
            .record(PV, AoRecord::new(0.0))
            .run(move |mut config| async move {
                epics_base_rs::server::db_server::announce_serving("probe");
                let db = config.db.clone();
                let manager = manager(&dir).await;
                config.autosave_manager = Some(manager.clone());
                let mut run = Box::pin(config.run_shell(Vec::new()));
                tokio::select! {
                    ended = &mut run => panic!("the shell ended: {ended:?}"),
                    () = save_one(&db, &dir, 1.0) => {}
                }
                match end {
                    End::Eof(stdin) => {
                        drop(stdin);
                        run.await?;
                    }
                    End::Dropped => drop(run),
                }
                put(&db, 2.0).await;
                until("ended", || task_ended(&manager)).await;
                assert!(saved(&dir, 1.0), "saved after the shell");
                Ok(())
            })
            .await
            .unwrap();
    }

    enum End {
        Eof(std::io::PipeWriter),
        Dropped,
    }

    #[epics_macros_rs::epics_test]
    async fn that_ends_ends_the_task() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let dir = tempfile::tempdir().unwrap();
        let (stdin, writer) = std::io::pipe().unwrap();
        shell_of(&stdin, dir.path(), End::Eof(writer)).await;
    }

    #[epics_macros_rs::epics_test]
    async fn that_is_dropped_ends_the_task() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let dir = tempfile::tempdir().unwrap();
        let (stdin, _writer) = std::io::pipe().unwrap();
        shell_of(&stdin, dir.path(), End::Dropped).await;
    }
}
