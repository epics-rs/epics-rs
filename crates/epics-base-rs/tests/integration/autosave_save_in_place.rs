//! C `write_it` opens the save file in place (save_restore.c:1771), so a
//! folder closed to new files and a symbolic link are no obstacle to it.
//! The save here goes beside the file and is renamed over it where the
//! folder allows that, at the end of the file's links, and in place where it
//! does not. The `.sav` and its `.savB` are never both cut.
#![cfg(unix)]

use std::io::{BufRead, BufReader};
use std::os::unix::fs::{PermissionsExt, symlink};
use std::path::{Path, PathBuf};

use epics_base_rs::server::autosave::backup::BackupConfig;
use epics_base_rs::server::autosave::save_file::read_save_file;
use epics_base_rs::server::autosave::save_set::{SaveSet, SaveSetConfig};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::records::ao::AoRecord;

const CHILD: &str = "AUTOSAVE_SAVE_IN_PLACE_DIR";
/// Enough of them that a save is more than one `write`.
const RECORDS: usize = 300;

/// An IOC's database with every record at `value`, and its set saving to
/// `sav`.
struct Ioc {
    db: PvDatabase,
    set: SaveSet,
}

fn names() -> Vec<String> {
    (0..RECORDS).map(|i| format!("RECORD_{i:04}")).collect()
}

impl Ioc {
    async fn at(sav: &Path, value: f64) -> Self {
        let db = PvDatabase::new();
        for name in names() {
            db.add_record(&name, Box::new(AoRecord::new(value)))
                .await
                .unwrap();
        }
        let set = SaveSet::new(SaveSetConfig {
            name: "s".into(),
            save_path: sav.to_path_buf(),
            request_file: None,
            request_pvs: names(),
            backup: BackupConfig { enable_savb: true },
            macros: Default::default(),
            macro_string: None,
            search_paths: Vec::new(),
        })
        .await
        .unwrap();
        Self { db, set }
    }

    /// The one value a new IOC's records have after the restore.
    async fn restored(sav: &Path) -> f64 {
        let ioc = Self::at(sav, -1.0).await;
        ioc.set.restore_once(&ioc.db).await.unwrap();
        let mut values: Vec<f64> = names()
            .iter()
            .map(|name| ioc.db.get_pv(name).unwrap().to_f64().unwrap())
            .collect();
        values.dedup();
        assert_eq!(values.len(), 1, "of one save: {values:?}");
        values[0]
    }
}

async fn save(sav: &Path, value: f64) {
    let ioc = Ioc::at(sav, value).await;
    ioc.set.save_once(&ioc.db).await.unwrap();
}

/// What the file holds, `None` for one that is cut.
async fn saved(file: &Path) -> Option<f64> {
    let entries = read_save_file(file).await.unwrap()?.entries;
    assert_eq!(entries.len(), RECORDS);
    Some(entries[0].value.as_str_lossy().parse().unwrap())
}

fn names_in(dir: &Path) -> Vec<String> {
    let mut names: Vec<_> = std::fs::read_dir(dir)
        .unwrap()
        .map(|e| e.unwrap().file_name().into_string().unwrap())
        .collect();
    names.sort();
    names
}

fn chmod(path: &Path, mode: u32) {
    std::fs::set_permissions(path, PermissionsExt::from_mode(mode)).unwrap();
}

/// A folder closed to new files until it is dropped.
struct Closed(tempfile::TempDir);

impl Closed {
    /// `None` for a user no permission binds (root).
    fn new(dir: tempfile::TempDir) -> Option<Self> {
        chmod(dir.path(), 0o555);
        let closed = Self(dir);
        std::fs::write(closed.0.path().join("probe"), "")
            .is_err()
            .then_some(closed)
    }

    fn sav(&self) -> PathBuf {
        self.0.path().join("s.sav")
    }

    fn savb(&self) -> PathBuf {
        self.0.path().join("s.savB")
    }
}

impl Drop for Closed {
    fn drop(&mut self) {
        chmod(self.0.path(), 0o755);
    }
}

/// A folder with both files of a save of 1.0, then closed.
async fn closed_after_a_save() -> Option<Closed> {
    let dir = tempfile::tempdir().unwrap();
    save(&dir.path().join("s.sav"), 1.0).await;
    Closed::new(dir)
}

#[epics_macros_rs::epics_test]
async fn a_folder_closed_to_new_files_is_saved_in_place() {
    let Some(closed) = closed_after_a_save().await else {
        return;
    };
    for value in [2.0, 3.0] {
        save(&closed.sav(), value).await;
        assert_eq!(saved(&closed.sav()).await, Some(value));
        assert_eq!(saved(&closed.savb()).await, Some(value));
    }
    assert_eq!(names_in(closed.0.path()), ["s.sav", "s.savB"]);
    assert_eq!(Ioc::restored(&closed.sav()).await, 3.0);
}

/// The rename does not ask the file's own mode, so an IOC that saved over
/// files it may not write goes on doing so.
#[epics_macros_rs::epics_test]
async fn a_read_only_sav_in_an_open_folder_is_replaced() {
    let dir = tempfile::tempdir().unwrap();
    let sav = dir.path().join("s.sav");
    save(&sav, 1.0).await;
    for file in ["s.sav", "s.savB"] {
        chmod(&dir.path().join(file), 0o444);
    }
    save(&sav, 2.0).await;
    assert_eq!(saved(&sav).await, Some(2.0));
    assert_eq!(saved(&dir.path().join("s.savB")).await, Some(2.0));
    assert_eq!(Ioc::restored(&sav).await, 2.0);
}

/// Links from `links` to `target`, saved through: the links stay, and the
/// files are where they lead.
async fn saved_through_links(target: &Path) {
    let links = tempfile::tempdir().unwrap();
    for file in ["s.sav", "s.savB"] {
        symlink(target.join(file), links.path().join(file)).unwrap();
    }
    let sav = links.path().join("s.sav");
    for value in [2.0, 3.0] {
        save(&sav, value).await;
        for file in ["s.sav", "s.savB"] {
            let link = links.path().join(file);
            assert!(std::fs::symlink_metadata(&link).unwrap().is_symlink());
            assert_eq!(saved(&target.join(file)).await, Some(value));
        }
    }
    assert_eq!(names_in(links.path()), ["s.sav", "s.savB"]);
    assert_eq!(names_in(target), ["s.sav", "s.savB"]);
    assert_eq!(Ioc::restored(&sav).await, 3.0);
}

#[epics_macros_rs::epics_test]
async fn a_linked_sav_is_saved_where_the_link_leads() {
    let target = tempfile::tempdir().unwrap();
    save(&target.path().join("s.sav"), 1.0).await;
    saved_through_links(target.path()).await;
}

#[epics_macros_rs::epics_test]
async fn a_link_to_a_read_only_sav_replaces_it_beside_the_target() {
    let target = tempfile::tempdir().unwrap();
    save(&target.path().join("s.sav"), 1.0).await;
    for file in ["s.sav", "s.savB"] {
        chmod(&target.path().join(file), 0o444);
    }
    saved_through_links(target.path()).await;
}

#[epics_macros_rs::epics_test]
async fn a_dangling_link_gets_its_target() {
    let target = tempfile::tempdir().unwrap();
    saved_through_links(target.path()).await;
}

#[epics_macros_rs::epics_test]
async fn a_link_into_a_closed_folder_is_saved_in_place() {
    let Some(closed) = closed_after_a_save().await else {
        return;
    };
    saved_through_links(closed.0.path()).await;
}

/// No rename leads from the link's file system to its target's.
#[cfg(target_os = "linux")]
#[epics_macros_rs::epics_test]
async fn a_link_into_another_file_system_is_saved_there() {
    use std::os::unix::fs::MetadataExt;
    let Ok(target) = tempfile::tempdir_in("/dev/shm") else {
        return;
    };
    let here = tempfile::tempdir().unwrap();
    let device = |dir: &tempfile::TempDir| std::fs::metadata(dir.path()).unwrap().dev();
    if device(&here) == device(&target) {
        return;
    }
    save(&target.path().join("s.sav"), 1.0).await;
    saved_through_links(target.path()).await;
}

/// A disk that takes the first bytes only, which `RLIMIT_FSIZE` shows. The
/// cut file is the one being written, and the other is whole.
#[cfg(target_os = "linux")]
#[epics_macros_rs::epics_test]
async fn a_full_disk_cuts_one_of_the_two_files_at_most() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let limit = |bytes| {
        let limit = libc::rlimit {
            rlim_cur: bytes,
            rlim_max: libc::RLIM_INFINITY,
        };
        // SAFETY: a valid rlimit, and a signal ignored in a process of the
        // test's own.
        unsafe {
            libc::signal(libc::SIGXFSZ, libc::SIG_IGN);
            assert_eq!(libc::setrlimit(libc::RLIMIT_FSIZE, &limit), 0);
        }
    };
    let Some(closed) = closed_after_a_save().await else {
        return;
    };
    let (sav, savb) = (closed.sav(), closed.savb());
    let ioc = Ioc::at(&sav, 2.0).await;

    limit(4096);
    for _ in 0..2 {
        assert!(ioc.set.save_once(&ioc.db).await.is_err());
        assert_eq!((saved(&sav).await, saved(&savb).await), (None, Some(1.0)));
    }
    assert_eq!(Ioc::restored(&sav).await, 1.0);
    limit(libc::RLIM_INFINITY);
    ioc.set.save_once(&ioc.db).await.unwrap();
    assert_eq!(
        (saved(&sav).await, saved(&savb).await),
        (Some(2.0), Some(2.0))
    );

    // The `.savB` the one that is cut, as by a kill in the copy to it.
    std::fs::write(&savb, "# cut\n").unwrap();
    let ioc = Ioc::at(&sav, 3.0).await;
    limit(4096);
    for _ in 0..2 {
        assert!(ioc.set.save_once(&ioc.db).await.is_err());
        assert_eq!((saved(&sav).await, saved(&savb).await), (Some(2.0), None));
    }
    assert_eq!(Ioc::restored(&sav).await, 2.0);
    limit(libc::RLIM_INFINITY);
    ioc.set.save_once(&ioc.db).await.unwrap();
    assert_eq!(
        (saved(&sav).await, saved(&savb).await),
        (Some(3.0), Some(3.0))
    );
}

/// Restores, then saves the next value and the next, each printed once it is
/// saved, until it is killed.
#[epics_macros_rs::epics_test]
async fn child_saves_until_killed() {
    if !own_process::is_child() {
        return;
    }
    let sav = PathBuf::from(std::env::var_os(CHILD).unwrap()).join("s.sav");
    let first = Ioc::restored(&sav).await as u32 + 1;
    for value in first..=u32::MAX {
        save(&sav, value.into()).await;
        println!("saved {value}");
    }
}

/// Killed at any point of a save in place, the IOC restores the last save it
/// finished or the one it was at.
#[epics_macros_rs::epics_test]
async fn a_kill_during_a_save_in_place_leaves_one_whole_file() {
    let Some(closed) = closed_after_a_save().await else {
        return;
    };
    for round in 0..8 {
        let mut child = own_process::Child::new("autosave_save_in_place::child_saves_until_killed");
        child
            .command()
            .env(CHILD, closed.0.path())
            .stderr(std::process::Stdio::null());
        let mut child = child.spawn();
        let finished = BufReader::new(child.stdout())
            .lines()
            .filter_map(|line| line.unwrap().strip_prefix("saved ")?.parse::<f64>().ok())
            .nth(round % 3)
            .expect("the child saves until it is killed");
        child.process().kill().unwrap();
        drop(child);
        let whole = [saved(&closed.sav()).await, saved(&closed.savb()).await];
        assert!(whole.iter().any(|v| v.is_some()), "{whole:?}");
        let restored = Ioc::restored(&closed.sav()).await;
        assert!(restored >= finished, "{restored} after {finished}");
    }
    assert_eq!(names_in(closed.0.path()), ["s.sav", "s.savB"]);
}
