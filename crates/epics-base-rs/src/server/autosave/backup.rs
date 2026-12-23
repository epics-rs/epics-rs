use std::fs::File;
use std::io::Write as _;
use std::path::{Path, PathBuf};
use std::sync::Once;
use std::time::{Duration, SystemTime};

use chrono::Local;
use epics_libcom_rs::cfmt::CFloat;

use super::error::AutosaveResult;
use super::format::END_MARKER;
use super::save_file::{SaveEntry, close, keep_access, sync, write_save_file_with_settings};
use super::settings::SrSettings;

/// A set's own backup policy. The sequence files and dated backups are
/// the IOC's ([`super::settings::SrSettings`]), as C's globals are.
#[derive(Debug, Clone)]
pub struct BackupConfig {
    /// Enable .savB backup (default: true)
    pub enable_savb: bool,
}

impl Default for BackupConfig {
    fn default() -> Self {
        Self { enable_savb: true }
    }
}

/// [`publish_bytes`] a copy of `src` at `dst`, as C `myFileCopy` does.
pub(super) async fn publish_copy(
    src: &Path,
    dst: &Path,
    settings: &SrSettings,
) -> AutosaveResult<()> {
    if settings.debug() >= 5 {
        crate::runtime::log::errlog_vprintf(format_args!(
            "../dbrestore.c:myFileCopy copying '{}' to '{}'\n",
            src.display(),
            dst.display()
        ));
    }
    let published = crate::runtime::fs::blocking({
        let (src, dst) = (src.to_path_buf(), dst.to_path_buf());
        // `true` with a source that would not open.
        move || {
            Ok(match std::fs::read(&src) {
                // C names the destination for anything after the read
                // (dbrestore.c:181-216).
                Ok(contents) => publish_bytes(&contents, &dst).map_err(|(step, e)| {
                    let what = match step {
                        PublishStep::Open => "Can't open file",
                        PublishStep::Write => "Error closing file",
                    };
                    (format!("{what} '{}'", dst.display()), e, false)
                }),
                Err(e) => Err((format!("Can't open file '{}'", src.display()), e, true)),
            })
        }
    })
    .await
    .unwrap_or_else(|e| Err((format!("Can't open file '{}'", dst.display()), e, false)));
    // Announced here rather than by the callers: this is the only place a
    // backup artefact is written, as C's `myFileCopy` is.
    match published {
        Ok(()) => Ok(()),
        Err((line, e, unread)) => {
            if unread {
                settings.note_io_error(false);
            }
            crate::runtime::log::errlog_vprintf(format_args!("../dbrestore.c:myFileCopy {line}\n"));
            Err(e.into())
        }
    }
}

/// Where a [`publish`] failed: at the open C has in its place, or in the
/// writer it was given.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum PublishStep {
    Open,
    Write,
}

/// Replace `dst` by the file `write` fills, all or nothing where its folder
/// allows it, and return the path written: the end of `dst`'s links.
///
/// **The single owner of every file autosave replaces but those in the
/// `.sav` format.** C opens each of them truncated in place
/// (dbrestore.c:192), so a full disk leaves the previous good file cut.
/// Writing a sibling temp path and renaming keeps the previous content until
/// the new one is whole; C defects not copied.
///
/// A folder or a mount that has no room for a second name beside `dst`, or
/// that refuses the new file the old one's owner, group, mode or access list
/// (see [`refused_beside`]), leaves only C's way: the file is written in place.
/// No other error leads there, since a disk that could not take the temp file
/// would cut the good one.
///
/// So does a `dst` that only an open can follow (see [`rename_target`]). A
/// crash cuts the file then, as it does C's: the first one written through a
/// link, or one whose name another account changes at that moment.
///
/// `write` fills and closes the file it is given at the path it is given,
/// and fails unless all of it is on the disk: the old content may be gone,
/// and the next file replaced may be the `.sav` this is the `.savB` of. It is
/// called again when its first file could not take `dst`'s place. `mode` is
/// that of a file not there yet.
pub(super) fn publish(
    dst: &Path,
    mode: u32,
    write: impl Fn(File, &Path) -> std::io::Result<()>,
) -> Result<PathBuf, (PublishStep, std::io::Error)> {
    publish_with(dst, mode, write, |tmp, dst| std::fs::rename(tmp, dst))
}

/// [`publish`] of `contents`, for C's `fopen(dst, "w")`.
pub(super) fn publish_bytes(
    contents: &[u8],
    dst: &Path,
) -> Result<(), (PublishStep, std::io::Error)> {
    publish(dst, 0o666, |mut file, _| {
        file.write_all(contents)?;
        sync(&file)?;
        close(file)
    })
    .map(drop)
}

/// [`publish_bytes`] over a file that is the user's and not the IOC's own
/// output: one that C's `fopen(dst, "w")` could not open stays, where the
/// rename would replace it whatever its mode and owner are.
pub(super) fn publish_over(
    contents: &[u8],
    dst: &Path,
) -> Result<(), (PublishStep, std::io::Error)> {
    match File::options().write(true).open(dst) {
        Err(e) if e.kind() != std::io::ErrorKind::NotFound => Err((PublishStep::Open, e)),
        _ => publish_bytes(contents, dst),
    }
}

fn publish_with(
    dst: &Path,
    mode: u32,
    write: impl Fn(File, &Path) -> std::io::Result<()>,
    rename: impl FnOnce(&Path, &Path) -> std::io::Result<()>,
) -> Result<PathBuf, (PublishStep, std::io::Error)> {
    let at = |step| move |e| (step, e);
    // C's `fopen("", "wb")`, for `write_save_file`'s empty `backup_file`.
    if dst.as_os_str().is_empty() {
        return Err(at(PublishStep::Open)(std::io::ErrorKind::NotFound.into()));
    }
    let in_place = |dst: &Path| {
        let file = made_with(mode).create(true).truncate(true).open(dst);
        let file = file.map_err(at(PublishStep::Open))?;
        write(file, dst).map_err(at(PublishStep::Write))
    };
    let name = dst;
    let Some(dst) = rename_target(name) else {
        return in_place(name).map(|()| name.to_path_buf());
    };
    let tmp = derived_name(&dst, ".tmp");
    // Whoever may write in the folder can have a link to another file there,
    // which would be written and given to `dst`'s owner.
    let _ = std::fs::remove_file(&tmp);
    // Nobody else's until it has the access of the one it replaces.
    let beside = made_with(if dst.exists() { 0o600 } else { mode })
        .create_new(true)
        .open(&tmp)
        .map_err(at(PublishStep::Open))
        .and_then(|file| {
            let kept = keep_access(&file, &dst);
            write(file, &tmp).map_err(at(PublishStep::Write))?;
            match kept {
                Err(e) if File::options().write(true).open(&dst).is_ok() => {
                    Err((PublishStep::Open, e))
                }
                // One C cannot open is replaced all the same, so that an IOC
                // goes on saving over a read-only `.sav`.
                _ => Ok(()),
            }
        })
        .and_then(|()| rename(&tmp, &dst).map_err(at(PublishStep::Open)));
    if beside.is_err() {
        // The rename never happened, so this temp file is the only trace of
        // the attempt; leaving it would accumulate one per failed cycle next
        // to the save set.
        let _ = std::fs::remove_file(&tmp);
    }
    match beside {
        Err((PublishStep::Open, e)) if refused_beside(&e) => in_place(name)?,
        beside => beside?,
    }
    Ok(dst)
}

/// To write a file, made with `mode` where there is none.
fn made_with(mode: u32) -> std::fs::OpenOptions {
    let mut options = File::options();
    options.write(true);
    #[cfg(unix)]
    std::os::unix::fs::OpenOptionsExt::mode(&mut options, mode);
    #[cfg(not(unix))]
    let _ = mode;
    options
}

/// Whether `e`, from making a file beside another, giving it that one's access
/// or renaming it over that one, says that this may not be done there:
/// a folder without write permission, one whose files only their owners may
/// remove or replace, a file that is a mount of its own, a name with no room
/// for the suffix. RTEMS's `rename` refuses every name that is taken
/// (`_rename_r`, "FIXME: This is not POSIX conform").
fn refused_beside(e: &std::io::Error) -> bool {
    use std::io::ErrorKind::*;
    matches!(
        e.kind(),
        PermissionDenied
            | ReadOnlyFilesystem
            | ResourceBusy
            | CrossesDevices
            | InvalidFilename
            | AlreadyExists
    )
}

/// The name a rename replaces the file `fopen(path, "wb")` writes at: `path`
/// itself, or the end of its symbolic links where the kernel follows them to
/// the same file.
///
/// `None` where only that open can say what is written: a device or a pipe,
/// which a rename would replace by a plain file; a link to a file that is not
/// there yet; one that the kernel does not follow, as another account's in a
/// folder like `/tmp`, or that has changed since it did.
///
/// What changes after this leads nowhere C's open does not: the kernel follows
/// the folders of the name each time, and a rename no link at its end.
fn rename_target(path: &Path) -> Option<PathBuf> {
    let next = |at: &Path| Some(at.parent()?.join(std::fs::read_link(at).ok()?));
    let opened = std::fs::metadata(path);
    if opened.as_ref().is_ok_and(|meta| !meta.is_file()) {
        return None;
    }
    let Some(first) = next(path) else {
        return Some(path.to_path_buf());
    };
    // Linux's `MAXSYMLINKS`, for links that lead in a circle.
    let end = std::iter::successors(Some(first), |at| next(at)).take(40);
    let end = end.last()?;
    is_at(&opened.ok()?, &end).then_some(end)
}

/// Whether the file at `path`, and no link there, is the one of `meta`.
#[cfg(unix)]
fn is_at(meta: &std::fs::Metadata, path: &Path) -> bool {
    use std::os::unix::fs::MetadataExt;
    std::fs::symlink_metadata(path).is_ok_and(|at| (at.dev(), at.ino()) == (meta.dev(), meta.ino()))
}

/// Only a unix kernel refuses a link for its owner.
#[cfg(not(unix))]
fn is_at(_: &std::fs::Metadata, _: &Path) -> bool {
    true
}

/// C `fGetDateStr` (fGetDateStr.c:79).
pub(super) fn date_str() -> String {
    Local::now().format("%y%m%d-%H%M%S").to_string()
}

/// C's `line` between two rows of `stars` `***`s.
pub(super) fn print_banner(stars: usize, line: &str) {
    let row = "*** ".repeat(stars - 1) + "***";
    crate::epics_println!("{row}\n{line}\n{row}");
}

/// Whether the `.savB` backup still holds the *outgoing* generation and
/// so has to be refreshed once the new `.sav` is on disk.
///
/// [`rotate_backups`] produces it before the `.sav` write and
/// [`publish_savb`] consumes it after, which is how C splits the same
/// rule across `write_save_file` (`save_restore.c` at `R6-0-20-g186f467`):
/// the pre-write half guarantees a usable `.savB`, the post-write half
/// advances it, and the post-write half is skipped exactly when the
/// pre-write half already wrote this generation (C's `BS_NEW`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SavbState {
    /// `.savB` backups are switched off for this set.
    Disabled,
    /// A valid `.savB` was already on disk, so it still holds the
    /// generation about to be replaced.
    Ok,
    /// It was missing or corrupt and has just been written from the values
    /// about to be saved, so it already holds the new generation.
    Rewritten,
}

/// C `check_file`'s answer (`BS_NONE`, `BS_BAD`, `BS_OK`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum FileState {
    None,
    Bad,
    Ok,
}

impl FileState {
    /// C's `BS_NONE`, `BS_BAD` and `BS_OK` values (save_restore.c:1637-1639).
    pub(super) fn code(self) -> i32 {
        match self {
            Self::None => 0,
            Self::Bad => 1,
            Self::Ok => 2,
        }
    }
}

/// C `check_file` (save_restore.c:1642-1690): a file that opens is good
/// when `<END>` starts 7 or 6 bytes before its end.
pub(super) async fn check_file(path: &Path, settings: &SrSettings) -> FileState {
    let path = path.to_path_buf();
    let debug = settings.debug();
    crate::runtime::fs::blocking(move || Ok(check_file_blocking(&path, debug)))
        .await
        .unwrap_or(FileState::None)
}

/// [`check_file`] on the calling thread. It reads only the tail, as C's
/// `fseek` and `fgets` do.
pub(super) fn check_file_blocking(path: &Path, debug: i32) -> FileState {
    use std::io::{Read as _, Seek as _, SeekFrom};
    let Ok(mut fd) = std::fs::File::open(path) else {
        return FileState::None;
    };
    for back in [7, 6] {
        if fd.seek(SeekFrom::End(-(back as i64))).is_err() {
            crate::epics_println!("save_restore:check_file: seek failed");
            return FileState::Bad;
        }
        let mut tail = Vec::with_capacity(back);
        let _ = (&mut fd).take(back as u64).read_to_end(&mut tail);
        // C's `fgets` of the rest cannot come back empty here, so its
        // "fgets failed" line has no counterpart.
        let tmpstr = fgets(&tail, back);
        if debug >= 5 {
            crate::epics_println!(
                "save_restore:check_file: tmpstr='{}'",
                String::from_utf8_lossy(tmpstr)
            );
        }
        if tmpstr.starts_with(END_MARKER.as_bytes()) {
            return FileState::Ok;
        }
    }
    FileState::Bad
}

/// Make sure a valid `.savB` exists *before* the `.sav` is overwritten.
///
/// C pivots this decision on the `.savB` itself, not on the `.sav`
/// ("Ensure that backup is ok before we overwrite .sav file."): a `.savB`
/// that is missing or does not end in `<END>` is rewritten from the values
/// about to be saved, and a corrupt one is kept aside as
/// `<name>.savB_SBAD_<yymmdd-HHMMSS>` first. Pivoting on the `.sav`
/// instead — which is what this module used to do — skips all of it
/// whenever the `.sav` is the file that is missing or corrupt, so the one
/// cycle that most needs a backup is the one that leaves a single usable
/// file behind.
///
/// A `.savB` that cannot be written aborts the cycle with the `.sav`
/// untouched, so a set never trades its last good generation for a
/// backup it failed to make.
async fn ensure_savb(
    sav_path: &Path,
    config: &BackupConfig,
    entries: &[SaveEntry],
    settings: &SrSettings,
) -> AutosaveResult<SavbState> {
    if !config.enable_savb {
        return Ok(SavbState::Disabled);
    }
    let savb = derived_name(sav_path, "B");
    let state = check_file(&savb, settings).await;
    if state == FileState::Ok {
        return Ok(SavbState::Ok);
    }

    let datetime = date_str();
    crate::epics_println!(
        "save_restore:write_save_file: Backup file ({}) bad or not found.  Writing a new one. [{datetime}]",
        savb.display()
    );
    // Only a `.savB` that is there has content worth keeping for
    // diagnosis, and losing that copy is not worth failing the cycle over.
    if state == FileState::Bad {
        let aside = derived_name(&savb, &format!("_SBAD_{datetime}"));
        if publish_copy(&savb, &aside, settings).await.is_err() {
            crate::epics_println!(
                "save_restore:write_save_file: myFileCopy() failed for '{}' -> '{}'",
                savb.display(),
                aside.display()
            );
        }
    }
    if let Err(e) = write_save_file_with_settings(
        &savb,
        entries,
        settings,
        &sav_path.file_name().unwrap_or_default().to_string_lossy(),
    )
    .await
    {
        print_banner(
            19,
            &format!("save_restore:write_save_file: Can't write new backup file. [{datetime}]"),
        );
        return Err(e);
    }
    Ok(SavbState::Rewritten)
}

/// Guarantee a usable `.savB` before writing a new `.sav` file. The
/// sequence files and dated backups are the save task's
/// ([`super::save_set::SaveSet::do_seq`],
/// [`super::save_set::SaveSet::do_periodic_dated_backup`]), as in C.
///
/// A failed rotation is reported rather than swallowed, and the caller
/// must not overwrite the `.sav` it could not preserve: the whole point
/// of the rotation is that the generation about to be replaced survives
/// somewhere else first.
///
/// The returned [`SavbState`] must be handed to [`publish_savb`] after the
/// `.sav` write; together they hold the invariant that a completed save
/// cycle always ends with a valid `.savB` alongside the new `.sav`.
pub async fn rotate_backups(
    sav_path: &Path,
    config: &BackupConfig,
    entries: &[SaveEntry],
    settings: &SrSettings,
) -> AutosaveResult<SavbState> {
    ensure_savb(sav_path, config, entries, settings).await
}

/// Advance `.savB` to the generation just written, which is the other
/// half of the rule [`rotate_backups`] starts.
///
/// Skipped precisely when the pre-write half already wrote this
/// generation into `.savB` (C's `backup_state != BS_NEW` guard), so the
/// file is never written twice in one cycle.
pub async fn publish_savb(
    sav_path: &Path,
    savb_state: SavbState,
    settings: &SrSettings,
) -> AutosaveResult<()> {
    if savb_state != SavbState::Ok {
        return Ok(());
    }
    publish_copy(sav_path, &derived_name(sav_path, "B"), settings).await
}

/// What C `fgets(buf, n, fp)` reads from `bytes`: at most `n - 1` bytes,
/// through the first newline.
fn fgets(bytes: &[u8], n: usize) -> &[u8] {
    let max = bytes.len().min(n.saturating_sub(1));
    let end = bytes[..max]
        .iter()
        .position(|&b| b == b'\n')
        .map_or(max, |at| at + 1);
    &bytes[..end]
}

/// Modification time of `path`, or `None` when the filesystem will not
/// say. A candidate whose age is unknown sorts oldest — `None < Some(_)`
/// — so it is still selectable when it is the only one left.
async fn modified_time(path: &Path) -> Option<SystemTime> {
    let path = path.to_path_buf();
    crate::runtime::fs::blocking(move || std::fs::metadata(&path)?.modified())
        .await
        .ok()
}

/// C `do_seq`'s first slot for a list (save_restore.c:2162-2179): the
/// first one `stat` cannot see, else the one modified longest ago.
pub(super) async fn oldest_seq_slot(sav_path: &Path, num_seq_files: usize) -> usize {
    let mut oldest = (0, None);
    for i in 0..num_seq_files {
        let Some(mtime) = modified_time(&derived_name(sav_path, &i.to_string())).await else {
            return i;
        };
        if oldest.1.is_none_or(|t| mtime < t) {
            oldest = (i, Some(mtime));
        }
    }
    oldest.0
}

/// The one maker of names from a save file's: `suffix` after the whole of
/// it, as C `strncat`s, so `auto.positions` and `auto.settings` share none.
pub(super) fn derived_name(name: &Path, suffix: &str) -> PathBuf {
    let mut s = name.as_os_str().to_os_string();
    s.push(suffix);
    PathBuf::from(s)
}

/// Whether folders can be listed here; where not, the console says once per
/// `said` what is left `undone`.
///
/// Not on RTEMS: its `struct dirent` is 280 bytes with the name at byte 22,
/// the libc crate's 272 with the name at 9. `std::fs::read_dir` lets
/// `readdir_r` write past that, and every name read is garbage.
pub(super) fn lists_folders(said: &Once, undone: &str) -> bool {
    let lists = !cfg!(target_os = "rtems");
    if !lists {
        said.call_once(|| {
            crate::runtime::log::errlog_vprintf(format_args!(
                "save_restore: folders cannot be listed on RTEMS: {undone}\n"
            ))
        });
    }
    lists
}

/// The name whose backups may be `fname`'s from release 0.38 or before,
/// which wrote `auto.savB` and `auto.sav0` for `auto.positions`.
///
/// None once a backup has been written under the present name, which is
/// newer, and none when another set of the same stem may have written them:
/// nothing in the file tells whose it is, and only its folder tells of the
/// other set.
async fn former_name(fname: &Path) -> Option<PathBuf> {
    static SAID: Once = Once::new();
    let former = fname.with_extension("sav");
    if former == fname
        || !lists_folders(
            &SAID,
            "backups that release 0.38 or before named <stem>.savB and <stem>.sav<n> \
             are not looked for",
        )
    {
        return None;
    }
    let (own, sav) = (
        fname.file_name()?.to_owned(),
        former.file_name()?.to_owned(),
    );
    let dir = match fname.parent() {
        Some(dir) if !dir.as_os_str().is_empty() => dir.to_path_buf(),
        _ => PathBuf::from("."),
    };
    // With the copies `check_restore_file` keeps of a bad one, `<n>_RBAD_…`.
    let is_backup = |suffix: &[u8]| {
        let digits = suffix.iter().take_while(|byte| byte.is_ascii_digit());
        let digits = digits.count();
        suffix.starts_with(b"B") || digits > 0 && matches!(suffix.get(digits), None | Some(b'_'))
    };
    let sole = crate::runtime::fs::blocking(move || {
        for entry in std::fs::read_dir(dir)? {
            let name = entry?.file_name();
            let bytes = name.as_encoded_bytes();
            let foreign = match bytes.strip_prefix(own.as_encoded_bytes()) {
                Some(suffix) if is_backup(suffix) => true,
                Some(suffix) if suffix.is_empty() || suffix.starts_with(b"_") => false,
                _ => {
                    let path = Path::new(&name);
                    let old = bytes.strip_prefix(sav.as_encoded_bytes());
                    path.with_extension("sav") == sav.as_os_str()
                        && !old.is_some_and(is_backup)
                        && !path
                            .extension()
                            .is_some_and(|e| e == "req" || e == "tmp" || e == "bu")
                }
            };
            if foreign {
                return Ok(false);
            }
        }
        Ok(true)
    });
    sole.await.unwrap_or(false).then_some(former)
}

/// [`fopen_and_check`]'s search after `fname` itself, or the name it tried
/// last.
async fn find_backup(fname: &Path, settings: &SrSettings) -> Result<(PathBuf, bool), PathBuf> {
    let log = |line: String| {
        crate::runtime::log::errlog_vprintf(format_args!("../dbrestore.c:fopen_and_check {line}\n"))
    };
    let savb = derived_name(fname, "B");
    log(format!("Trying backup file '{}'", savb.display()));
    if check_restore_file(&savb, settings).await {
        return Ok((savb, false));
    }
    // Every slot is tried, as in C; the ones `stat` dates younger than C's
    // 1e9 s horizon (:1265, :1281) first, closest to now first. C tries the
    // closest and then the next numbers round (:1296-1304), which after
    // the newest is the oldest; that C defect is not kept.
    let now = SystemTime::now();
    let mut slots = Vec::new();
    for i in 0..settings.seq_files() {
        let path = derived_name(fname, &i.to_string());
        let mtime = modified_time(&path).await;
        if let Some(mtime) = mtime
            && settings.debug() >= 5
        {
            // `fabs(difftime(currTime, st_mtime))`, both whole seconds.
            let secs = |t: SystemTime| {
                t.duration_since(SystemTime::UNIX_EPOCH)
                    .map_or(0, |d| d.as_secs() as i64)
            };
            let ctime = chrono::DateTime::<Local>::from(mtime).format("%a %b %e %H:%M:%S %Y\n");
            log(format!("'{}' modified at {ctime}", path.display()));
            log(format!(
                "'{}' is {:.6} seconds old",
                path.display(),
                CFloat((secs(now) - secs(mtime)).abs() as f64)
            ));
        }
        let age = mtime
            .map(|mtime| now.duration_since(mtime).unwrap_or_else(|e| e.duration()))
            .filter(|age| *age < Duration::from_secs(1_000_000_000));
        slots.push((age.is_none(), age, path));
    }
    slots.sort();
    let mut last = derived_name(fname, "0");
    if slots.first().is_none_or(|(undated, ..)| *undated) {
        log("Can't figure out which seq file is most recent,".to_string());
        log(format!(
            "so I'm just going to start with '{}'.",
            last.display()
        ));
    }
    for (.., path) in slots {
        log(format!("Trying backup file '{}'", path.display()));
        if check_restore_file(&path, settings).await {
            return Ok((path, true));
        }
        last = path;
    }
    Err(last)
}

/// C `fopen_and_check` (dbrestore.c:1236-1311): the file a boot restore
/// reads — `fname`, then `fname` + `B`, then the sequence files — and
/// whether it is a sequence file (C's `*status = 1`), under `settings`'
/// `save_restoreNumSeqFiles` and `save_restoreDatedBackupFiles`.
///
/// C tries the slot closest in time to now and then the slots after it in
/// index order, wrapping, which after a bad newest slot is the OLDEST one,
/// since `do_seq` writes round-robin. That is a C defect: here the slots are
/// tried closest first, all of them.
pub async fn fopen_and_check(fname: &Path, settings: &SrSettings) -> Option<(PathBuf, bool)> {
    let log = |line: String| {
        crate::runtime::log::errlog_vprintf(format_args!("../dbrestore.c:fopen_and_check {line}\n"))
    };
    let first = check_restore_file(fname, settings).await;
    if settings.debug() >= 1 {
        // C prints the `FILE *`; any address stands for a file that opened.
        let fd = if first {
            format!("{:p}", fname.as_os_str().as_encoded_bytes().as_ptr())
        } else {
            "(nil)".to_string()
        };
        crate::epics_println!("fopen_and_check: checkFile returned {fd}");
    }
    if first {
        return Some((fname.to_path_buf(), false));
    }
    let mut last = match find_backup(fname, settings).await {
        Ok(found) => return Some(found),
        Err(last) => last,
    };
    if let Some(former) = former_name(fname).await {
        last = match find_backup(&former, settings).await {
            Ok(found) => return Some(found),
            Err(last) => last,
        };
    }
    log("Can't find a file to restore from...".to_string());
    log(format!("...last tried '{}'. I give up.", last.display()));
    crate::epics_println!("save_restore: **********************************\n");
    None
}

/// A `.sav` file's bytes, which C's `checkFile` and `fgets` read; every
/// reader judges and parses these, so a byte that is not UTF-8 changes no
/// verdict.
pub(super) async fn read_sav(path: &Path) -> std::io::Result<Vec<u8>> {
    let path = path.to_path_buf();
    crate::runtime::fs::blocking(move || std::fs::read(path)).await
}

/// C `checkFile`'s verdict on a file it opened.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Trust {
    /// Its header names a version older than `<END>`, or `<END>` is where
    /// C looks.
    Trusted,
    /// `<END>` is not where C looks, so C keeps an `_RBAD_` copy.
    NotTrusted,
    /// Empty, or too short for the marker: C gives up without a word.
    Unread,
}

/// C `checkFile`'s test of a file's `bytes` (dbrestore.c:1155-1219), the
/// one every restore applies: `<END>` starts 6 or 7 bytes before the end,
/// so at most two bytes follow it, unless the header names a version
/// below 1.8. C's lines print only when `debug` is given.
pub(super) fn check_file_bytes(bytes: &[u8], debug: Option<i32>) -> Trust {
    // C's stream: `fgets` from `pos`, which a failed `fseek` leaves alone.
    let mut pos = 0;
    let gets = |pos: &mut usize, n: usize| -> Option<&[u8]> {
        let line = fgets(bytes.get(*pos..).filter(|b| !b.is_empty())?, n);
        *pos += line.len();
        Some(line)
    };
    // An empty file C gives up on without a word (:1159-1161).
    // C's `PATH_SIZE + 50` buffer (save_restore.h:85).
    let Some(header) = gets(&mut pos, 255 + 50) else {
        return Trust::Unread;
    };
    // The number after the header's first `R`, else its first `V`.
    let tag = header
        .iter()
        .position(|&b| b == b'R')
        .or_else(|| header.iter().position(|&b| b == b'V'));
    // C trusts a header with no version (dbrestore.c:1165-1169), and since
    // autosave 8804347 the "Autosave release" header it writes has none, so
    // it restores a torn .sav over a good .savB. A C regression, not
    // copied: only an explicit version below 1.8 skips the `<END>` test.
    if let Some(at) = tag {
        let version = if header.get(at + 1).is_some_and(u8::is_ascii_digit) {
            crate::runtime::stdlib::strtod(&header[at + 1..]).value
        } else {
            0.0
        };
        if debug.is_some_and(|debug| debug >= 2) {
            crate::epics_println!("checkFile: version={:.6}", CFloat(version));
        }
        if version < 1.8 {
            return Trust::Trusted;
        }
    }
    let len = bytes.len();
    for (back, line) in [(6, 1183), (7, 1202)] {
        match len.checked_sub(back) {
            Some(start) => pos = start,
            // `fseek`'s EINVAL, a C library errno and not an OS error: 22
            // and this text in glibc, musl, newlib and the Windows CRT.
            None if debug.is_some() => super::save_file::print_errno(
                "checkFile: fseek error ",
                "../dbrestore.c",
                line,
                22,
                "Invalid argument",
            ),
            None => {}
        }
        // A file too short for the marker C gives up on without a word.
        let Some(tail) = gets(&mut pos, back) else {
            return Trust::Unread;
        };
        if debug.is_some_and(|debug| debug >= 5) {
            crate::epics_println!(
                "checkFile: files ends with '{}'",
                String::from_utf8_lossy(tail)
            );
        }
        if tail.starts_with(END_MARKER.as_bytes()) {
            return Trust::Trusted;
        }
    }
    Trust::NotTrusted
}

/// C `checkFile` (dbrestore.c:1137-1234): whether `file` opens and
/// [`check_file_bytes`] trusts it; one it finds no `<END>` in is copied to
/// `file` + `_RBAD_[date]`.
async fn check_restore_file(file: &Path, settings: &SrSettings) -> bool {
    let log = |line: String| {
        crate::runtime::log::errlog_vprintf(format_args!("../dbrestore.c:checkFile {line}\n"))
    };
    let debug = settings.debug();
    if debug >= 2 {
        crate::epics_println!("checkFile: entry");
    }
    let Ok(bytes) = read_sav(file).await else {
        log(format!("Can't open file '{}'.", file.display()));
        return false;
    };
    match check_file_bytes(&bytes, Some(debug)) {
        Trust::Trusted => return true,
        Trust::Unread => return false,
        Trust::NotTrusted => {}
    }
    log(format!("File '{}' is not trusted.", file.display()));
    let rbad = derived_name(
        file,
        &format!(
            "_RBAD_{}",
            if settings.dated_backup_files() {
                date_str()
            } else {
                String::new()
            }
        ),
    );
    if publish_copy(file, &rbad, settings).await.is_err() {
        log(format!(
            "myFileCopy() failed for '{}' -> '{}'",
            file.display(),
            rbad.display()
        ));
    }
    false
}

#[cfg(test)]
mod tests {
    use super::*;

    /// `myFileCopy` counts a source it cannot open as an I/O error, and
    /// no other failure of the copy (dbrestore.c:181-195).
    #[crate::epics_test]
    async fn only_an_unopened_copy_source_is_an_io_error() {
        let dir = tempfile::tempdir().unwrap();
        let settings = SrSettings::default();
        let missing = dir.path().join("missing");
        let _ = publish_copy(&missing, &dir.path().join("b"), &settings).await;
        assert_eq!(settings.io_errors(), 1);
        let src = dir.path().join("a");
        std::fs::write(&src, "x").unwrap();
        let _ = publish_copy(&src, &missing.join("b"), &settings).await;
        assert_eq!(settings.io_errors(), 1);
    }

    fn names_in(dir: &Path) -> Vec<String> {
        let mut names: Vec<_> = std::fs::read_dir(dir)
            .unwrap()
            .map(|e| e.unwrap().file_name().into_string().unwrap())
            .collect();
        names.sort();
        names
    }

    /// A rename the folder or the mount refuses leaves C's way, in place;
    /// after an error of the disk the file stays as it was.
    #[test]
    fn a_refused_rename_writes_the_file_in_place() {
        use std::io::ErrorKind::*;
        for (kind, left) in [
            (PermissionDenied, "new"),
            (ReadOnlyFilesystem, "new"),
            (ResourceBusy, "new"),
            (CrossesDevices, "new"),
            (AlreadyExists, "new"),
            (StorageFull, "old, and longer"),
            (QuotaExceeded, "old, and longer"),
            (Other, "old, and longer"),
        ] {
            let dir = tempfile::tempdir().unwrap();
            let file = dir.path().join("x.req");
            std::fs::write(&file, "old, and longer").unwrap();
            let published = publish_with(
                &file,
                0o666,
                |mut file, _| file.write_all(b"new"),
                |tmp, _| {
                    assert_eq!(std::fs::read(tmp).unwrap(), b"new");
                    Err(kind.into())
                },
            );
            assert_eq!(published.is_ok(), left == "new", "{kind}");
            assert_eq!(std::fs::read_to_string(&file).unwrap(), left, "{kind}");
            assert_eq!(names_in(dir.path()), ["x.req"], "{kind}");
        }
    }

    #[test]
    fn a_temporary_name_that_stays_taken_leaves_the_write_in_place() {
        let dir = tempfile::tempdir().unwrap();
        let file = dir.path().join("x.req");
        std::fs::write(&file, "old, and longer").unwrap();
        std::fs::create_dir(dir.path().join("x.req.tmp")).unwrap();
        publish_bytes(b"new", &file).unwrap();
        assert_eq!(std::fs::read(&file).unwrap(), b"new");
        assert_eq!(names_in(dir.path()), ["x.req", "x.req.tmp"]);
    }

    /// In a sticky folder, where only its owner may remove it.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_temporary_file_of_another_account_is_left_alone() {
        use std::os::unix::fs::{MetadataExt, PermissionsExt, chown};
        // SAFETY: no arguments.
        if unsafe { libc::geteuid() } != 0 {
            return;
        }
        let dir = tempfile::tempdir().unwrap();
        std::fs::set_permissions(dir.path(), PermissionsExt::from_mode(0o1777)).unwrap();
        let (file, tmp) = (dir.path().join("x.req"), dir.path().join("x.req.tmp"));
        for (path, text, owner) in [(&file, "old", 1), (&tmp, "theirs", 2)] {
            std::fs::write(path, text).unwrap();
            std::fs::set_permissions(path, PermissionsExt::from_mode(0o666)).unwrap();
            chown(path, Some(owner), Some(owner)).unwrap();
        }
        std::thread::scope(|threads| {
            threads.spawn(|| {
                // SAFETY: a number, for this thread alone.
                unsafe { libc::setfsuid(1) };
                publish_bytes(b"new", &file).unwrap();
            });
        });
        for (path, text, owner) in [(&file, "new", 1), (&tmp, "theirs", 2)] {
            assert_eq!(std::fs::read_to_string(path).unwrap(), text);
            assert_eq!(std::fs::metadata(path).unwrap().uid(), owner);
        }
    }

    /// Of root's rights an IOC may have the one to give files away alone. It can
    /// still read back what it saved, where it could read the old file.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_file_given_away_is_read_back_and_replaces_the_old_one() {
        use std::os::unix::fs::{MetadataExt, PermissionsExt, chown};
        // SAFETY: no arguments.
        let (user, group) = unsafe { (libc::geteuid(), libc::getegid()) };
        if user != 0 {
            return;
        }
        for (mode, group) in [(0o666, 1), (0o664, group), (0o604, 1)] {
            let dir = tempfile::tempdir().unwrap();
            let file = dir.path().join("x.sav");
            std::fs::write(&file, "old").unwrap();
            std::fs::set_permissions(&file, PermissionsExt::from_mode(mode)).unwrap();
            chown(&file, Some(1), Some(group)).unwrap();
            let old = File::open(&file).unwrap();
            let published = std::thread::scope(|threads| {
                let run = threads.spawn(|| {
                    only_cap_chown().then(|| {
                        publish(&file, 0o666, |mut new, at| {
                            new.write_all(b"new")?;
                            close(new)?;
                            assert_eq!(std::fs::read(at)?, b"new");
                            Ok(())
                        })
                    })
                });
                run.join().unwrap()
            });
            let Some(published) = published else {
                return;
            };
            published.unwrap();
            assert_eq!(std::fs::read_to_string(&file).unwrap(), "new", "{mode:o}");
            let old = std::io::read_to_string(old).unwrap();
            assert_eq!(old, "old", "{mode:o}: cut and not replaced");
            let is = std::fs::metadata(&file).unwrap();
            let is = (is.uid(), is.gid(), is.mode() & 0o7777);
            assert_eq!(is, (1, group, mode), "{mode:o}");
            assert_eq!(names_in(dir.path()), ["x.sav"], "{mode:o}");
        }
    }

    /// Leaves this thread `CAP_CHOWN` alone, and says whether it could.
    #[cfg(target_os = "linux")]
    fn only_cap_chown() -> bool {
        // `_LINUX_CAPABILITY_VERSION_3`, of the calling thread.
        let header = [0x2008_0522_u32, 0];
        // The effective, permitted and inheritable ones, 32 at a time.
        let chown = [[1_u32, 1, 0], [0; 3]];
        // SAFETY: both as `capset` reads them.
        unsafe { libc::syscall(libc::SYS_capset, header.as_ptr(), chown.as_ptr()) == 0 }
    }

    /// The first bytes fit and the rest do not, which `RLIMIT_FSIZE` shows
    /// without a full disk.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_file_that_does_not_fit_leaves_the_old_one() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let dir = tempfile::tempdir().unwrap();
        let file = dir.path().join("x.req");
        std::fs::write(&file, "old").unwrap();
        let four = libc::rlimit {
            rlim_cur: 4,
            rlim_max: libc::RLIM_INFINITY,
        };
        // SAFETY: a valid rlimit, and a signal ignored in a process of the
        // test's own.
        unsafe {
            libc::signal(libc::SIGXFSZ, libc::SIG_IGN);
            assert_eq!(libc::setrlimit(libc::RLIMIT_FSIZE, &four), 0);
        }
        let failed = publish_bytes(b"12345", &file).unwrap_err();
        assert_eq!(failed.0, PublishStep::Write);
        assert_eq!(failed.1.raw_os_error(), Some(libc::EFBIG));
        assert_eq!(std::fs::read(&file).unwrap(), b"old");
        assert_eq!(names_in(dir.path()), ["x.req"]);
    }

    /// The file appears where the link leads, as `fopen` makes it, and the
    /// link stays.
    #[cfg(unix)]
    #[test]
    fn a_link_is_written_through_before_its_target_is_there() {
        let dir = tempfile::tempdir().unwrap();
        let (links, files) = (dir.path().join("links"), dir.path().join("files"));
        for made in [&links, &files] {
            std::fs::create_dir(made).unwrap();
        }
        let link = links.join("x.req");
        std::os::unix::fs::symlink("y.req", &link).unwrap();
        std::os::unix::fs::symlink("../files/x.req", links.join("y.req")).unwrap();
        for text in ["first", "second"] {
            publish_bytes(text.as_bytes(), &link).unwrap();
            assert_eq!(std::fs::read_to_string(files.join("x.req")).unwrap(), text);
            assert!(std::fs::symlink_metadata(&link).unwrap().is_symlink());
            assert_eq!(names_in(&links), ["x.req", "y.req"]);
            assert_eq!(names_in(&files), ["x.req"]);
        }
    }

    /// A pipe, as a device, is written to and stays what it is.
    #[cfg(unix)]
    #[test]
    fn a_pipe_is_written_to_and_not_replaced() {
        use std::os::unix::{ffi::OsStrExt, fs::FileTypeExt};
        let dir = tempfile::tempdir().unwrap();
        let (pipe, link) = (dir.path().join("pipe"), dir.path().join("link"));
        let name = std::ffi::CString::new(pipe.as_os_str().as_bytes()).unwrap();
        // SAFETY: a NUL-terminated path.
        assert_eq!(unsafe { libc::mkfifo(name.as_ptr(), 0o600) }, 0);
        std::os::unix::fs::symlink("pipe", &link).unwrap();
        // Both ways, so that no open waits for the other end.
        let mut end = File::options().read(true).write(true).open(&pipe).unwrap();
        publish_bytes(b"new", &link).unwrap();
        assert!(
            std::fs::metadata(&link).unwrap().file_type().is_fifo(),
            "replaced"
        );
        let mut read = [0; 3];
        std::io::Read::read_exact(&mut end, &mut read).unwrap();
        assert_eq!(&read, b"new");
        assert_eq!(names_in(dir.path()), ["link", "pipe"]);
    }

    /// The 40 links Linux follows are followed, and a circle of them, which
    /// it refuses, ends.
    #[cfg(target_os = "linux")]
    #[test]
    fn as_many_links_are_followed_as_an_open_does() {
        let dir = tempfile::tempdir().unwrap();
        let at = |i: usize| dir.path().join(i.to_string());
        for i in 0..40 {
            std::os::unix::fs::symlink((i + 1).to_string(), at(i)).unwrap();
        }
        std::fs::write(at(40), "old").unwrap();
        let old = File::open(at(40)).unwrap();
        publish_bytes(b"new", &at(0)).unwrap();
        assert!((0..40).all(|i| std::fs::symlink_metadata(at(i)).unwrap().is_symlink()));
        assert_eq!(std::fs::read(at(40)).unwrap(), b"new");
        let old = std::io::read_to_string(old).unwrap();
        assert_eq!(old, "old", "cut and not replaced");

        std::fs::remove_file(at(40)).unwrap();
        std::os::unix::fs::symlink("0", at(40)).unwrap();
        let (step, e) = publish_bytes(b"new", &at(0)).unwrap_err();
        assert_eq!(step, PublishStep::Open);
        assert_eq!(e.raw_os_error(), Some(libc::ELOOP));
        assert!((0..41).all(|i| std::fs::symlink_metadata(at(i)).unwrap().is_symlink()));
    }

    /// The rename is over the name itself or over the file its links lead to;
    /// where they lead to none, only the open is left.
    #[cfg(unix)]
    #[test]
    fn a_link_is_renamed_over_only_where_it_leads_to_a_file() {
        for (name, link, renamed, opens) in [
            ("file", None, Some("file"), true),
            ("new", None, Some("new"), true),
            ("link", Some("file"), Some("file"), true),
            ("link", Some("new"), None, true),
            ("link", Some("link"), None, false),
            ("link", Some("no/file"), None, false),
        ] {
            let dir = tempfile::tempdir().unwrap();
            std::fs::write(dir.path().join("file"), "old").unwrap();
            let at = dir.path().join(name);
            if let Some(link) = link {
                std::os::unix::fs::symlink(link, &at).unwrap();
            }
            let over = std::cell::RefCell::new(None);
            let published = publish_with(
                &at,
                0o666,
                |mut file, _| file.write_all(b"new"),
                |tmp, dst| {
                    *over.borrow_mut() = Some(dst.to_path_buf());
                    std::fs::rename(tmp, dst)
                },
            );
            let case = format!("{name} -> {link:?}");
            assert_eq!(over.take(), renamed.map(|to| dir.path().join(to)), "{case}");
            assert_eq!(published.is_ok(), opens, "{case}");
            if opens {
                assert_eq!(std::fs::read(&at).unwrap(), b"new", "{case}");
            }
            assert_eq!(at.is_symlink(), link.is_some(), "{case}");
        }
    }

    /// A link's text can name another file than the one the kernel follows it
    /// to, here one that is removed and still open.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_link_is_followed_by_the_kernel_and_not_by_its_text() {
        let dir = tempfile::tempdir().unwrap();
        let (file, other) = (dir.path().join("x"), dir.path().join("x (deleted)"));
        let mut open = File::options()
            .read(true)
            .write(true)
            .create_new(true)
            .open(&file)
            .unwrap();
        std::fs::remove_file(&file).unwrap();
        std::fs::write(&other, "other").unwrap();
        let fd = std::os::fd::AsRawFd::as_raw_fd(&open);
        let link = PathBuf::from(format!("/proc/self/fd/{fd}"));
        assert_eq!(std::fs::read_link(&link).unwrap(), other);
        publish_bytes(b"new", &link).unwrap();
        let mut text = String::new();
        std::io::Read::read_to_string(&mut open, &mut text).unwrap();
        assert_eq!(text, "new");
        assert_eq!(std::fs::read_to_string(&other).unwrap(), "other");
    }

    /// In a folder like `/tmp` the kernel follows no other account's link,
    /// and what it leads to is neither written nor made.
    #[cfg(target_os = "linux")]
    #[test]
    fn another_accounts_link_in_a_sticky_folder_is_not_followed() {
        use std::os::unix::fs::{PermissionsExt, lchown, symlink};
        // SAFETY: no arguments.
        if unsafe { libc::geteuid() } != 0 {
            return;
        }
        let (dir, ours) = (tempfile::tempdir().unwrap(), tempfile::tempdir().unwrap());
        std::fs::set_permissions(dir.path(), PermissionsExt::from_mode(0o1777)).unwrap();
        std::fs::write(ours.path().join("file"), "ours").unwrap();
        for name in ["file", "new"] {
            let link = dir.path().join(name);
            symlink(ours.path().join(name), &link).unwrap();
            lchown(&link, Some(1), Some(1)).unwrap();
            // `fs.protected_symlinks`
            let refused = File::options().append(true).create(true).open(&link);
            if refused.is_ok() {
                return;
            }
            let (step, e) = publish_bytes(b"new", &link).unwrap_err();
            assert_eq!(step, PublishStep::Open);
            assert_eq!(e.raw_os_error(), Some(libc::EACCES));
            assert!(link.is_symlink());
        }
        assert_eq!(names_in(ours.path()), ["file"]);
        let text = std::fs::read_to_string(ours.path().join("file")).unwrap();
        assert_eq!(text, "ours");
    }
}
