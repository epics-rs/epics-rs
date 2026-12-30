//! A folder for each process alone for what `tempfile` makes.
//!
//! `tempfile` draws its names from the clock and the thread's id, so two test
//! programs that begin to draw in one tick of Windows' clock draw the same
//! ones. Unix says of a taken name that it exists, and `tempfile` draws the
//! next. Windows denies access to a file whose name a directory has, or
//! something still being deleted, and `tempfile` gives that to its caller.

use std::path::{Path, PathBuf};
use std::sync::OnceLock;
use std::sync::atomic::{AtomicUsize, Ordering};

/// Set on a started [`crate::Child`] to the folder its parent made for it.
pub(crate) const GIVEN: &str = "OWN_PROCESS_TEMP";

/// The number of this process's next folder.
static NEXT: AtomicUsize = AtomicUsize::new(0);

/// What this process made for itself, and its id then.
static OWN: OnceLock<Option<(u32, PathBuf)>> = OnceLock::new();

/// The folder of a [`crate::Child`], removed with all that is in it: a child
/// that is killed removes nothing.
pub(crate) struct Folder(PathBuf);

impl Folder {
    pub(crate) fn new() -> Option<Self> {
        make_in(&std::env::temp_dir(), &NEXT).map(Self)
    }

    pub(crate) fn path(&self) -> &Path {
        &self.0
    }
}

impl Drop for Folder {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

/// Has `tempfile` draw in the folder the parent made for this process, else
/// in one made here and removed at the exit unless something is left in it.
/// Without either, `tempfile` keeps the shared folder. `TMPDIR` and its like
/// stay: what processes share by it, such as `named-port`'s leases, they go on
/// sharing.
///
/// # Safety
///
/// As for [`crate::install_loopback_env`].
pub(crate) unsafe fn draw_in_own_dir() {
    OWN.get_or_init(|| {
        if let Some(given) = std::env::var_os(GIVEN) {
            // Not for the programs this one starts.
            // SAFETY: the caller's.
            unsafe { std::env::remove_var(GIVEN) };
            let _ = tempfile::env::override_temp_dir(Path::new(&given));
            return None;
        }
        let dir = make_in(&std::env::temp_dir(), &NEXT)?;
        tempfile::env::override_temp_dir(&dir).ok()?;
        // SAFETY: `remove_own` does not unwind.
        unsafe { libc::atexit(remove_own) };
        Some((std::process::id(), dir))
    });
}

/// A name this process has not asked for yet. Taken ones are left by a process
/// of this id that was killed; one refused for another reason ends the search
/// after some more.
fn make_in(shared: &Path, next: &AtomicUsize) -> Option<PathBuf> {
    (0..100)
        .map(|_| next.fetch_add(1, Ordering::Relaxed))
        .map(|n| shared.join(format!("rs-{}-{n}", std::process::id())))
        .find(|dir| std::fs::create_dir(dir).is_ok())
}

extern "C" fn remove_own() {
    // A forked child exits with its parent's handlers.
    if let Some(Some((pid, dir))) = OWN.get()
        && *pid == std::process::id()
    {
        let _ = std::fs::remove_dir(dir);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Child, is_child};
    use std::io::{BufRead, BufReader, Read};

    /// Draws a file, says where, and keeps it until its stdin ends.
    #[test]
    fn draws_a_file_as_a_child() {
        if !is_child() {
            return;
        }
        assert_eq!(std::env::var_os(GIVEN), None);
        fastrand::seed(7);
        let file = tempfile::NamedTempFile::new().unwrap();
        println!("{}", file.path().display());
        std::io::stdin().read_to_end(&mut Vec::new()).unwrap();
    }

    const DRAWING: &str = "temp::tests::draws_a_file_as_a_child";

    fn drawing() -> Child {
        Child::new(DRAWING)
    }

    fn drawn_by(child: Child) -> PathBuf {
        let out = child.output();
        assert!(out.status.success(), "{out:?}");
        String::from_utf8(out.stdout).unwrap().trim_end().into()
    }

    fn assert_folder_gone(drawn: &Path) {
        let dir = drawn.parent().unwrap();
        assert_eq!(dir.parent(), Some(&*std::env::temp_dir()));
        assert!(!dir.exists(), "{}", dir.display());
    }

    #[test]
    fn a_name_two_processes_draw_is_one_of_each() {
        fastrand::seed(7);
        let held = tempfile::tempdir().unwrap();
        let drawn = drawn_by(drawing());
        assert_eq!(drawn.file_name(), held.path().file_name());
        assert_ne!(drawn, held.path());
    }

    #[test]
    fn a_program_no_child_started_takes_its_folder_with_it() {
        let out = drawing().command().arg("--nocapture").output().unwrap();
        assert!(out.status.success(), "{out:?}");
        let drawn = crate::test_stdout(DRAWING, &out.stdout, out.status.code());
        assert_folder_gone(Path::new(String::from_utf8(drawn).unwrap().trim_end()));
    }

    #[test]
    fn a_process_has_folders_for_any_number_of_children() {
        let folders: Vec<_> = (0..250).map(|_| Folder::new()).collect();
        assert!(folders.iter().all(Option::is_some));
    }

    #[test]
    fn a_child_not_started_has_no_folder() {
        if !is_child() {
            let out = Child::of_this_test().output();
            assert!(out.status.success(), "{out:?}");
            return;
        }
        // A process of this id that was killed may have left some.
        let of_this = format!("rs-{}-", std::process::id());
        let folders = || {
            let shared = std::fs::read_dir(std::env::temp_dir()).unwrap();
            let names = shared.flatten().map(|entry| entry.file_name());
            names
                .filter(|name| name.to_string_lossy().starts_with(&of_this))
                .count()
        };
        let before = folders();
        let _child = Child::of_this_test();
        assert_eq!(folders(), before);
    }

    #[test]
    fn a_killed_childs_files_go_with_it() {
        let mut child = drawing();
        child.command().stdin(std::process::Stdio::piped());
        let mut running = child.spawn();
        let mut drawn = String::new();
        BufReader::new(running.stdout())
            .read_line(&mut drawn)
            .unwrap();
        let drawn = Path::new(drawn.trim_end());
        assert!(drawn.exists(), "{}", drawn.display());
        drop(running);
        assert_folder_gone(drawn);
    }

    #[test]
    fn a_folder_left_by_a_process_of_this_id_is_not_taken() {
        let shared = tempfile::tempdir().unwrap();
        let [left, own] = [(); 2].map(|()| make_in(shared.path(), &AtomicUsize::new(0)).unwrap());
        assert_ne!(own, left);
        assert!(own.is_dir());
    }
}
