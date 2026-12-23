//! C writes each file autosave replaces in place (save_restore.c:1771,
//! dbrestore.c:192, :1484, verify.c:73), so the file stays its owner's and
//! its group's, and keeps its mode and its access list.
#![cfg(all(target_os = "linux", target_arch = "x86_64"))]

use std::ffi::{CStr, CString};
use std::os::unix::ffi::OsStrExt;
use std::os::unix::fs::{MetadataExt, PermissionsExt, chown, symlink};
use std::path::{Path, PathBuf};
use std::sync::Arc;

use epics_base_rs::server::autosave::backup::BackupConfig;
use epics_base_rs::server::autosave::save_set::{SaveSet, SaveSetConfig};
use epics_base_rs::server::autosave::settings::SrSettings;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::records::ao::AoRecord;

const CHILD: &str = "AUTOSAVE_REPLACE_REFUSED_DIR";
const ROOM: &str = "AUTOSAVE_REPLACE_REFUSED_ROOM";
const OLD: &str = "# old\nA 1.5\nB 3\n<END>\n";

/// Files, whether they are the IOC's own output, and what replaces them.
type Files = (&'static [&'static str], bool, fn(&Path));

/// Every file autosave replaces.
const FILES: [Files; 4] = [
    (&["s.sav", "s.savB", "s.sav0"], true, |dir| {
        let out = saves(dir, libc::RLIM_INFINITY);
        assert!(out.status.success(), "{out:?}");
    }),
    (&["sav/s.sav.bu"], true, |dir| {
        let script = "set_pass1_restoreFile(\"s.sav\")\niocInit\n";
        super::autosave_untrusted_sav_fallback::run(dir, 0, script);
    }),
    (&["x.req"], false, |dir| {
        let line = "makeAutosaveFileFromDbInfo(\"x\", \"autosaveFields\")";
        super::autosave_req_build::outputs_of(dir, line);
    }),
    (&["r.sav", "r.savB"], false, |dir| {
        let line = "asVerify(\"s.sav\", -1, \"DIR/r.sav\")";
        super::autosave_as_verify::output_of(dir, line);
    }),
];

/// [`child_saves`] on a disk that takes `room` bytes a file.
fn saves(dir: &Path, room: libc::rlim_t) -> std::process::Output {
    let mut child = own_process::Child::new("autosave_replace_refused::child_saves");
    child.command().env(CHILD, dir).env(ROOM, room.to_string());
    child.output()
}

/// One save of a set, and its sequence file.
#[epics_macros_rs::epics_test]
async fn child_saves() {
    if !own_process::is_child() {
        return;
    }
    let dir = PathBuf::from(std::env::var_os(CHILD).unwrap());
    let db = PvDatabase::new();
    db.add_record("A", Box::new(AoRecord::new(1.0)))
        .await
        .unwrap();
    let config = SaveSetConfig {
        name: "s".into(),
        save_path: dir.join("s.sav"),
        request_file: None,
        request_pvs: vec!["A".into()],
        backup: BackupConfig { enable_savb: true },
        macros: Default::default(),
        macro_string: None,
        search_paths: Vec::new(),
    };
    let settings = Arc::new(SrSettings::default());
    settings.set_num_seq_files(1);
    let set = SaveSet::new_with_settings(config, settings).await.unwrap();
    let limit = libc::rlimit {
        rlim_cur: std::env::var(ROOM).unwrap().parse().unwrap(),
        rlim_max: libc::RLIM_INFINITY,
    };
    // SAFETY: a valid rlimit, and a signal ignored in this child.
    unsafe {
        libc::signal(libc::SIGXFSZ, libc::SIG_IGN);
        assert_eq!(libc::setrlimit(libc::RLIMIT_FSIZE, &limit), 0);
    }
    set.save_once(&db).await.unwrap();
    set.do_seq(&db).await;
}

/// One of [`FILES`] before it was replaced and after.
struct Replaced {
    file: &'static str,
    ours: bool,
    was: std::fs::Metadata,
    is: std::fs::Metadata,
    was_list: Vec<u8>,
    is_list: Vec<u8>,
    text: String,
}

impl Replaced {
    fn in_place(&self) -> bool {
        self.was.ino() == self.is.ino()
    }
}

/// Each of [`FILES`] replaced where an [`OLD`] one `prepare` has seen is.
fn replace_each(prepare: impl Fn(&Path)) -> Vec<Replaced> {
    let mut replaced = Vec::new();
    for (files, ours, replace) in FILES {
        let dir = tempfile::tempdir().unwrap();
        std::fs::create_dir(dir.path().join("sav")).unwrap();
        // What `asVerify` reads, and what the boot restores.
        std::fs::write(dir.path().join("s.sav"), OLD).unwrap();
        std::fs::write(dir.path().join("sav/s.sav"), "# s\nA 5\n<END>\n").unwrap();
        for file in files {
            std::fs::write(dir.path().join(file), OLD).unwrap();
            prepare(&dir.path().join(file));
        }
        let meta = |file| std::fs::metadata(dir.path().join(file)).unwrap();
        let list = |file| list_of(&dir.path().join(file));
        let was: Vec<_> = files.iter().map(|file| (meta(file), list(file))).collect();
        replace(dir.path());
        for (file, (was, was_list)) in files.iter().zip(was) {
            assert!(!dir.path().join(format!("{file}.tmp")).exists(), "{file}");
            replaced.push(Replaced {
                file,
                ours,
                was,
                is: meta(file),
                was_list,
                is_list: list(file),
                text: std::fs::read_to_string(dir.path().join(file)).unwrap(),
            });
        }
    }
    replaced
}

const LIST: &CStr = c"system.posix_acl_access";
const LIST_OF_NEW_FILES: &CStr = c"system.posix_acl_default";

fn c_path(path: &Path) -> CString {
    CString::new(path.as_os_str().as_bytes()).unwrap()
}

/// The access list of the file at `path`, empty where it has none.
fn list_of(path: &Path) -> Vec<u8> {
    let mut list = vec![0u8; 4096];
    let (path, at) = (c_path(path), list.as_mut_ptr().cast());
    // SAFETY: C strings, and room for the length given.
    let len = unsafe { libc::getxattr(path.as_ptr(), LIST.as_ptr(), at, list.len()) };
    list.truncate(len.max(0) as usize);
    list
}

/// `setfacl -m u:4242:rw` on a file its group may only read, and whether the
/// file system takes it.
fn give_list(path: &Path, name: &CStr) -> bool {
    const NOBODY: u32 = u32::MAX;
    let (owner, user, group, mask, other) = (0x01, 0x02, 0x04, 0x10, 0x20);
    let mut list = 2u32.to_le_bytes().to_vec();
    for (tag, rights, id) in [
        (owner, 6, NOBODY),
        (user, 6, 4242),
        (group, 4, NOBODY),
        (mask, 6, NOBODY),
        (other, 4, NOBODY),
    ] {
        list.extend(u16::to_le_bytes(tag));
        list.extend(u16::to_le_bytes(rights));
        list.extend(u32::to_le_bytes(id));
    }
    let (path, at) = (c_path(path), list.as_ptr().cast());
    // SAFETY: C strings, and a list of the length given.
    unsafe { libc::setxattr(path.as_ptr(), name.as_ptr(), at, list.len(), 0) == 0 }
}

/// Makes each of `calls` fail with `errno` on this thread and in the
/// processes it starts.
fn refuse(calls: &[libc::c_long], errno: i32) {
    const LD_W_ABS: u16 = 0x20;
    const JEQ_K: u16 = 0x15;
    const RET_K: u16 = 0x06;
    let op = |code, jt, k| libc::sock_filter { code, jt, jf: 0, k };
    let mut prog = vec![op(LD_W_ABS, 0, 0)]; // seccomp_data.nr
    for (i, call) in calls.iter().enumerate() {
        prog.push(op(JEQ_K, (calls.len() - i) as u8, *call as u32));
    }
    prog.push(op(RET_K, 0, libc::SECCOMP_RET_ALLOW));
    prog.push(op(RET_K, 0, libc::SECCOMP_RET_ERRNO | errno as u32));
    let fprog = libc::sock_fprog {
        len: prog.len() as u16,
        filter: prog.as_ptr() as *mut _,
    };
    // SAFETY: `fprog` points at `prog`, live across both calls.
    unsafe {
        assert_eq!(libc::prctl(libc::PR_SET_NO_NEW_PRIVS, 1, 0, 0, 0), 0);
        let mode = libc::SECCOMP_MODE_FILTER;
        assert_eq!(libc::prctl(libc::PR_SET_SECCOMP, mode, &fprog), 0);
    }
}

/// A group this user may give a file to, which new files do not have.
fn another_group() -> Option<u32> {
    let mut groups = [0; 64];
    // SAFETY: room for the 64 groups it is told of, and no arguments.
    let (n, own) = unsafe {
        (
            libc::getgroups(groups.len() as i32, groups.as_mut_ptr()),
            libc::getegid(),
        )
    };
    let groups = groups.iter().take(n.max(0) as usize);
    groups.copied().find(|group| *group != own)
}

/// Two accounts that share a folder by its group: a file made anew is given
/// to the old one's group, and where that is refused the old one is written.
#[test]
fn a_replaced_file_stays_its_groups() {
    let Some(group) = another_group() else {
        return;
    };
    let given = |file: &Path| chown(file, None, Some(group)).unwrap();
    let refusals = [libc::EPERM, libc::EINVAL, libc::EOVERFLOW];
    for refusal in std::iter::once(None).chain(refusals.map(Some)) {
        if let Some(errno) = refusal {
            // The filter installed last answers.
            refuse(&[libc::SYS_fchown], errno);
        }
        for r in replace_each(given) {
            assert_ne!(r.text, OLD, "{}", r.file);
            assert_eq!(r.in_place(), refusal.is_some(), "{} {refusal:?}", r.file);
            assert_eq!(r.is.gid(), group, "{}", r.file);
            assert_eq!(r.is.mode(), r.was.mode(), "{}", r.file);
        }
    }
}

/// `setfacl` names the accounts that share a file, and the folder's default
/// list those of its new files: the new one is given the list of the old one,
/// or loses its own, and where that is refused the old one is written.
#[test]
fn a_replaced_file_keeps_its_access_list() {
    let probe = tempfile::NamedTempFile::new().unwrap();
    if !give_list(probe.path(), LIST) {
        return;
    }
    let listed = |file: &Path| assert!(give_list(file, LIST));
    let bare = |file: &Path| {
        assert!(give_list(file.parent().unwrap(), LIST_OF_NEW_FILES));
        // SAFETY: C strings.
        unsafe { libc::removexattr(c_path(file).as_ptr(), LIST.as_ptr()) };
        assert!(list_of(file).is_empty());
    };
    let replaced = |prepare: &dyn Fn(&Path), refusal: Option<i32>| {
        for r in replace_each(prepare) {
            assert_ne!(r.text, OLD, "{}", r.file);
            assert_eq!(r.in_place(), refusal.is_some(), "{} {refusal:?}", r.file);
            assert_eq!(r.is_list, r.was_list, "{} {refusal:?}", r.file);
            assert_eq!(r.is.mode(), r.was.mode(), "{} {refusal:?}", r.file);
        }
    };
    replaced(&listed, None);
    replaced(&bare, None);
    for errno in [libc::EPERM, libc::EOPNOTSUPP] {
        refuse(&[libc::SYS_fsetxattr, libc::SYS_fremovexattr], errno);
        replaced(&listed, Some(errno));
        replaced(&bare, Some(errno));
    }
}

/// The room for it is proved beside the old one before that is written, and
/// is none where the old one's owner has no more.
#[test]
fn a_full_disk_leaves_a_file_of_another_group() {
    let Some(group) = another_group() else {
        return;
    };
    for (errno, room) in [
        (libc::EPERM, OLD.len() as u64),
        (libc::EDQUOT, libc::RLIM_INFINITY),
    ] {
        refuse(&[libc::SYS_fchown], errno);
        let dir = tempfile::tempdir().unwrap();
        for file in ["s.sav", "s.savB"] {
            std::fs::write(dir.path().join(file), OLD).unwrap();
            chown(dir.path().join(file), None, Some(group)).unwrap();
        }
        let out = saves(dir.path(), room);
        assert!(!out.status.success(), "{out:?}");
        for file in ["s.sav", "s.savB"] {
            let text = std::fs::read_to_string(dir.path().join(file)).unwrap();
            assert_eq!(text, OLD, "{file}: {out:?}");
        }
    }
}

/// One it can neither give back nor open is replaced where it is the IOC's
/// own output, which is saved on, and stays where it is the user's.
#[test]
fn a_read_only_file_of_another_group_is_replaced_where_it_is_the_iocs() {
    let Some(group) = another_group() else {
        return;
    };
    refuse(&[libc::SYS_fchown], libc::EPERM);
    let prepare = |file: &Path| {
        chown(file, None, Some(group)).unwrap();
        std::fs::set_permissions(file, PermissionsExt::from_mode(0o444)).unwrap();
    };
    let probe = tempfile::NamedTempFile::new().unwrap();
    prepare(probe.path());
    if std::fs::File::options()
        .write(true)
        .open(probe.path())
        .is_ok()
    {
        return; // root
    }
    for r in replace_each(prepare) {
        assert_eq!(r.text != OLD, r.ours, "{}", r.file);
        assert_eq!(r.in_place(), !r.ours, "{}", r.file);
    }
}

/// As on RTEMS, where each file was written once and never again.
#[test]
fn a_rename_that_refuses_a_taken_name_leaves_the_write_in_place() {
    let renames = [libc::SYS_rename, libc::SYS_renameat, libc::SYS_renameat2];
    refuse(&renames, libc::EEXIST);
    for r in replace_each(|_| ()) {
        assert_ne!(r.text, OLD, "{}", r.file);
        assert!(r.in_place(), "{}", r.file);
    }
}

/// The owner of the folder can have a link to a file of root's at the name the
/// new file is made at. Neither is that written nor given away.
#[test]
fn a_file_linked_at_the_temporary_name_stays_as_it_is() {
    let outside = tempfile::tempdir().unwrap();
    let victim = outside.path().join("victim");
    std::fs::write(&victim, "secret").unwrap();
    std::fs::set_permissions(&victim, PermissionsExt::from_mode(0o600)).unwrap();
    let was = std::fs::metadata(&victim).unwrap();
    // SAFETY: no arguments.
    let owner = (unsafe { libc::geteuid() } == 0).then_some(1);
    for link in [symlink::<&Path, PathBuf>, std::fs::hard_link] {
        let planted = |file: &Path| {
            chown(file, owner, owner).unwrap();
            link(&victim, format!("{}.tmp", file.display()).into()).unwrap();
        };
        for r in replace_each(planted) {
            assert!(r.text != OLD && r.text != "secret", "{}", r.file);
            assert!(!r.in_place() && r.is.ino() != was.ino(), "{}", r.file);
            assert_eq!(r.is.uid(), r.was.uid(), "{}", r.file);
        }
        let is = std::fs::metadata(&victim).unwrap();
        assert_eq!(std::fs::read_to_string(&victim).unwrap(), "secret");
        assert_eq!(
            (is.uid(), is.gid(), is.mode()),
            (was.uid(), was.gid(), was.mode())
        );
    }
}
