//! The save task's life in an IOC: as long as its protocol runner.

use std::convert::Infallible;
use std::sync::{Arc, Weak};

use tokio::sync::watch;

use super::manager::{AutosaveBuilder, AutosaveManager};
use super::save_set::{SaveSetConfig, SaveStrategy};
use crate::runtime::exit::{self, Closer, EndWait};
use crate::runtime::task::run_blocking;
use crate::server::database::PvDatabase;

/// Await `runner` with the save task running: `manager`'s, or else that of a
/// manager built for `config`. With neither, or with a manager that was
/// started before, awaits `runner` alone.
///
/// No save starts once `runner` has ended or been dropped, or the exit
/// callbacks have run. A save under way by then is finished before this
/// returns, its drop does or the callbacks do, as C's `save_restoreShutdown`
/// waits for its task (save_restore.c:771-775). A task that hangs in anything
/// but a save has 10 s ([`exit::CALL_LIMIT`]). A drop blocks its thread for that wait: a `main` that drops its runner
/// returns next, and runs no exit callback.
pub async fn with_autosave<T>(
    db: &Arc<PvDatabase>,
    manager: Option<Arc<AutosaveManager>>,
    config: Option<(SaveSetConfig, SaveStrategy)>,
    runner: impl Future<Output = T>,
) -> T {
    let manager = match (manager, config) {
        (None, Some((set, method))) => Some(Arc::new(
            AutosaveBuilder::new().add_set(set, method).build().await,
        )),
        (manager, _) => manager,
    };
    let mut task = None;
    if let Some(manager) = manager {
        SaveTask::start(manager, db.clone(), |started| task = Some(started));
    }
    saving_while(|| task.clone(), runner).await
}

/// Await `runner`, and let the save task end with it. `task` is asked then,
/// for a `create_*_set` can start one while `runner` runs.
pub(crate) async fn saving_while<T>(
    task: impl Fn() -> Option<Arc<SaveTask>>,
    runner: impl Future<Output = T>,
) -> T {
    let _dropped = StopOnDrop(&task);
    let ended = runner.await;
    if let Some(task) = task() {
        task.stop().await;
    }
    ended
}

struct StopOnDrop<'a, F: Fn() -> Option<Arc<SaveTask>>>(&'a F);

impl<F: Fn() -> Option<Arc<SaveTask>>> Drop for StopOnDrop<'_, F> {
    fn drop(&mut self) {
        if let Some(task) = (self.0)() {
            task.stop_blocking();
        }
    }
}

/// A manager's save task, which the exit callbacks stop if nothing has
/// before.
#[derive(Debug)]
pub(crate) struct SaveTask {
    manager: Weak<AutosaveManager>,
    /// Closes once the task has ended.
    over: watch::Receiver<Option<Infallible>>,
    saver: Closer,
}

impl SaveTask {
    /// Start `manager`'s task, and return whether it runs. `owner` and the exit
    /// callbacks have it before it begins, for a save has to be waited for from
    /// its first moment on.
    pub(crate) fn start(
        manager: Arc<AutosaveManager>,
        db: Arc<PvDatabase>,
        owner: impl FnOnce(Arc<Self>),
    ) -> bool {
        let weak = Arc::downgrade(&manager);
        let saver = manager.settings().saver().clone();
        manager.start_holding(db, || {
            let (closes, over) = watch::channel(None);
            let task = Arc::new(Self {
                manager: weak,
                over,
                saver,
            });
            // C's `epicsAtExit(save_restoreShutdown)` (save_restore.c:2354).
            let at_exit = task.clone();
            exit::at_exit("save_restore", move || at_exit.stop_blocking());
            owner(task);
            closes
        })
    }

    /// Tell the task to stop: the wait for it, which no time cuts short while
    /// it saves.
    fn leave(&self) -> EndWait {
        if let Some(manager) = self.manager.upgrade() {
            manager.shutdown();
        }
        // An IOC may be dropped by a process that goes on.
        self.saver.end_wait().own_limit(!exit::begun())
    }

    async fn stop(&self) {
        let wait = self.leave();
        let mut over = self.over.clone();
        wait.wait_async(over.changed()).await;
    }

    /// [`Self::stop`] for a caller that cannot await. The task has a thread of
    /// its own, so this may hold up the only one of a runtime.
    fn stop_blocking(&self) {
        let wait = self.leave();
        run_blocking(|| wait.wait(|_| self.over.has_changed().is_err()));
    }
}

#[cfg(test)]
mod tests {
    use std::time::{Duration, Instant};

    use super::*;
    use crate::runtime::exit::call_at_exits;
    use crate::runtime::time::deadline_from_now;
    use crate::server::autosave::backup::BackupConfig;
    use crate::server::records::ao::AoRecord;

    /// An exit that comes as the task starts is not too early to stop it.
    #[test]
    fn the_exit_callbacks_have_the_task_before_it_begins() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let dir = tempfile::tempdir().unwrap();
        let set = SaveSetConfig {
            name: "x".into(),
            save_path: dir.path().join("x.sav"),
            request_file: None,
            request_pvs: vec!["X".into()],
            backup: BackupConfig::default(),
            macros: Default::default(),
            macro_string: None,
            search_paths: Vec::new(),
        };
        let trigger_pv = "X".into();
        let builder = AutosaveBuilder::new().add_set(set, SaveStrategy::Triggered { trigger_pv });
        let db = Arc::new(PvDatabase::new());
        let manager = crate::runtime::task::block_on_sync(async {
            let x = Box::new(AoRecord::new(1.0));
            db.add_record("X", x).await.unwrap();
            Arc::new(builder.build().await)
        });
        let manager = manager.unwrap();

        let mut exit = None;
        let started = SaveTask::start(manager.clone(), db, |_| {
            exit = Some(std::thread::spawn(call_at_exits));
            let deadline = deadline_from_now(fact_budget::FACT_BUDGET);
            while !*manager.shutdown.borrow() {
                assert!(Instant::now() < deadline, "no callback stops the task");
                std::thread::sleep(Duration::from_millis(1));
            }
        });
        assert!(started);
        exit.unwrap().join().unwrap();
        assert!(!dir.path().join("x.sav").exists());
    }

    /// The exit called on the thread that saves does not wait for the save.
    #[test]
    fn a_save_may_end_the_process() {
        if own_process::is_child() {
            let (_runs, over) = watch::channel(None);
            let saver = Closer::new("the save_restore task");
            let task = SaveTask {
                manager: Weak::new(),
                over,
                saver: saver.clone(),
            };
            exit::at_exit("save_restore", move || task.stop_blocking());
            let _saving = saver.begin_with("save file 'x.sav'");
            exit::exit(3);
        }
        let begun = Instant::now();
        let output = own_process::Child::of_this_test().output();
        let stderr = String::from_utf8_lossy(&output.stderr);
        assert_eq!(output.status.code(), Some(3), "{stderr}");
        let named = "exit: the save_restore task has not ended, not waiting for it";
        assert!(stderr.contains(named), "{stderr}");
        assert!(begun.elapsed() < exit::CALL_LIMIT, "{stderr}");
    }
}
