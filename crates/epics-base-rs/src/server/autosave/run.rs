//! The save task's life in an IOC: as long as its protocol runner.

use std::convert::Infallible;
use std::pin::pin;
use std::sync::{Arc, Once, OnceLock, Weak};
use std::task::Context;
use std::time::{Duration, Instant};

use tokio::sync::watch;

use super::manager::{AutosaveBuilder, AutosaveManager};
use super::save_set::{SaveSetConfig, SaveStrategy};
use crate::runtime::task::{ThreadDrive, run_blocking, sleep_background};
use crate::runtime::time::deadline_from_now;
use crate::server::database::PvDatabase;

/// Await `runner` with the save task running: `manager`'s, or else that of a
/// manager built for `config`. With neither, or with a manager that was
/// started before, awaits `runner` alone.
///
/// No save starts once `runner` has ended or been dropped, or the exit
/// callbacks have run. A save under way by then is finished before this
/// returns, its drop does or the callbacks do, as C's `save_restoreShutdown`
/// waits for its task (save_restore.c:771-775), but for 10 s at most in all:
/// C's wait has no bound, so a dead file server keeps its process from ending.
/// A drop blocks its thread for that wait: a `main` that drops its runner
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
    /// Until when the ways out wait for it, set by the first of them.
    by: OnceLock<Instant>,
    left: Once,
}

impl SaveTask {
    const SAVED_WITHIN: Duration = Duration::from_secs(10);

    /// Start `manager`'s task, and return whether it runs. `owner` and the exit
    /// callbacks have it before it begins, for a save has to be waited for from
    /// its first moment on.
    pub(crate) fn start(
        manager: Arc<AutosaveManager>,
        db: Arc<PvDatabase>,
        owner: impl FnOnce(Arc<Self>),
    ) -> bool {
        let weak = Arc::downgrade(&manager);
        manager.start_holding(db, || {
            let (closes, over) = watch::channel(None);
            let task = Arc::new(Self {
                manager: weak,
                over,
                by: OnceLock::new(),
                left: Once::new(),
            });
            // C's `epicsAtExit(save_restoreShutdown)` (save_restore.c:2354).
            let at_exit = task.clone();
            crate::runtime::exit::at_exit("save_restore", move || at_exit.stop_blocking());
            owner(task);
            closes
        })
    }

    /// Stop the task: until when to wait for its save under way.
    fn leave(&self) -> Instant {
        if let Some(manager) = self.manager.upgrade() {
            manager.shutdown();
        }
        *self
            .by
            .get_or_init(|| deadline_from_now(Self::SAVED_WITHIN))
    }

    async fn stop(&self) {
        let by = self.leave();
        let mut over = self.over.clone();
        tokio::select! {
            biased;
            _ = over.changed() => {}
            () = sleep_background(by.saturating_duration_since(Instant::now())) => self.leave_behind(),
        }
    }

    /// [`Self::stop`] for a caller that cannot await. The task has a thread of
    /// its own, so this may hold up the only one of a runtime.
    fn stop_blocking(&self) {
        let by = self.leave();
        let ended = run_blocking(|| {
            let mut over = self.over.clone();
            // Past its coop budget a tokio task's poll wakes only through the
            // scheduler this wait holds up.
            let mut over = pin!(tokio::task::unconstrained(over.changed()));
            let drive = ThreadDrive::enter();
            let mut cx = Context::from_waker(drive.waker());
            while over.as_mut().poll(&mut cx).is_pending() {
                if Instant::now() >= by {
                    return false;
                }
                drive.park(Some(by));
            }
            true
        });
        if !ended {
            self.leave_behind();
        }
    }

    /// Say, once for all ways out, what has not ended in time.
    fn leave_behind(&self) {
        self.left.call_once(|| {
            let sets = self.manager.upgrade().map(|m| m.sets()).unwrap_or_default();
            let files: Vec<String> = sets
                .iter()
                .filter_map(|(set, _)| Some(format!("'{}'", set.unfinished()?.display())))
                .collect();
            let late = match &files[..] {
                [] => "the task has not ended".to_string(),
                files => format!("the save of {} has not finished", files.join(", ")),
            };
            crate::runtime::log::errlog_vprintf(format_args!(
                "save_restore: {late} within {} s, not waiting for it\n",
                Self::SAVED_WITHIN.as_secs()
            ));
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::runtime::exit::call_at_exits;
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
        let started = SaveTask::start(manager.clone(), db, |task| {
            exit = Some(std::thread::spawn(call_at_exits));
            let deadline = deadline_from_now(fact_budget::FACT_BUDGET);
            while task.by.get().is_none() {
                assert!(Instant::now() < deadline, "no callback stops the task");
                std::thread::sleep(Duration::from_millis(1));
            }
        });
        assert!(started);
        exit.unwrap().join().unwrap();
        assert!(!dir.path().join("x.sav").exists());
    }
}
