//! The append-only file of line records behind the audit log and the event
//! recorder.

use std::fs::File;
use std::io::{self, Write};
use std::path::{Path, PathBuf};

use epics_base_rs::runtime::log::errlog_vprintf;

/// Every record goes to the file the path names at that moment, so a rotation
/// needs no signal. A record that does not get there is an error to the
/// caller, and the console is told when that starts and when it ends.
#[derive(Debug)]
pub(crate) struct LogFile {
    what: &'static str,
    /// `None` for an adopted handle, which nothing can be followed by.
    path: Option<PathBuf>,
    file: File,
    /// The last write stopped inside its line.
    torn: bool,
    lost: u64,
}

impl LogFile {
    pub fn open(what: &'static str, path: &Path) -> io::Result<Self> {
        // The IOC shell's `cd` moves what a relative path names.
        let path = std::path::absolute(path)?;
        let file = open(&path)?;
        Ok(Self {
            path: Some(path),
            ..Self::adopt(what, file)
        })
    }

    pub fn adopt(what: &'static str, file: File) -> Self {
        Self {
            what,
            path: None,
            file,
            torn: false,
            lost: 0,
        }
    }

    pub fn append(&mut self, line: &str) -> io::Result<()> {
        // With no way to the new file, the one still open beats none.
        let followed = self.follow();
        let done = self.write_line(line).and(followed);
        match &done {
            Ok(()) if self.lost > 0 => {
                errlog_vprintf(format_args!(
                    "{}: written again, {} records lost\n",
                    self.name(),
                    self.lost
                ));
                self.lost = 0;
            }
            Ok(()) => {}
            Err(e) => {
                if self.lost == 0 {
                    errlog_vprintf(format_args!("{}: {e}; records are lost\n", self.name()));
                }
                self.lost += 1;
            }
        }
        done
    }

    fn follow(&mut self) -> io::Result<()> {
        if let Some(path) = &self.path
            && !names(path, &self.file)?
        {
            self.file = open(path)?;
            self.torn &= self.file.metadata()?.len() > 0;
        }
        Ok(())
    }

    fn write_line(&mut self, line: &str) -> io::Result<()> {
        let mut bytes = Vec::with_capacity(line.len() + 2);
        if self.torn {
            bytes.push(b'\n');
        }
        bytes.extend_from_slice(line.as_bytes());
        bytes.push(b'\n');
        let mut left = &bytes[..];
        while !left.is_empty() {
            match self.file.write(left) {
                Ok(0) => return Err(io::ErrorKind::WriteZero.into()),
                Ok(n) => {
                    left = &left[n..];
                    self.torn = !left.is_empty();
                }
                Err(e) if e.kind() == io::ErrorKind::Interrupted => {}
                Err(e) => return Err(e),
            }
        }
        Ok(())
    }

    fn name(&self) -> String {
        match &self.path {
            Some(path) => format!("{} {}", self.what, path.display()),
            None => self.what.to_owned(),
        }
    }
}

fn open(path: &Path) -> io::Result<File> {
    std::fs::OpenOptions::new()
        .create(true)
        .append(true)
        .open(path)
}

#[cfg(unix)]
fn names(path: &Path, file: &File) -> io::Result<bool> {
    use std::os::unix::fs::MetadataExt;
    let now = match std::fs::metadata(path) {
        Err(e) if e.kind() == io::ErrorKind::NotFound => return Ok(false),
        now => now?,
    };
    let held = file.metadata()?;
    Ok((now.dev(), now.ino()) == (held.dev(), held.ino()))
}

/// std has no file identity to compare here, so each record opens the path.
#[cfg(not(unix))]
fn names(_path: &Path, _file: &File) -> io::Result<bool> {
    Ok(false)
}

#[cfg(all(test, unix))]
mod tests {
    use super::*;

    fn read(path: &Path) -> String {
        std::fs::read_to_string(path).unwrap()
    }

    #[test]
    fn a_record_goes_to_the_file_the_path_names() {
        let dir = tempfile::tempdir().unwrap();
        let (path, old) = (dir.path().join("log"), dir.path().join("log.1"));
        let mut log = LogFile::open("test log", &path).unwrap();
        log.append("one").unwrap();
        log.append("two").unwrap();

        // logrotate `nocreate`: the name is free until the next record.
        std::fs::rename(&path, &old).unwrap();
        log.append("three").unwrap();
        assert_eq!((&*read(&old), &*read(&path)), ("one\ntwo\n", "three\n"));

        // `create`: a new empty file has the name.
        std::fs::rename(&path, &old).unwrap();
        std::fs::write(&path, "").unwrap();
        log.append("four").unwrap();
        assert_eq!((&*read(&old), &*read(&path)), ("three\n", "four\n"));

        // `copytruncate`: the same file, emptied.
        std::fs::write(&path, "").unwrap();
        log.append("five").unwrap();
        assert_eq!(read(&path), "five\n");
    }

    #[test]
    fn with_no_way_to_the_new_file_the_old_one_is_written() {
        let dir = tempfile::tempdir().unwrap();
        let (path, old) = (dir.path().join("log"), dir.path().join("log.1"));
        let mut log = LogFile::open("test log", &path).unwrap();
        std::fs::rename(&path, &old).unwrap();
        std::fs::create_dir(&path).unwrap();
        assert!(log.append("one").is_err(), "the path does not have it");
        assert_eq!(read(&old), "one\n");

        std::fs::remove_dir(&path).unwrap();
        log.append("two").unwrap();
        assert_eq!(read(&path), "two\n");
    }

    /// A process of its own: the errlog and the file size limit are the
    /// process's.
    #[test]
    #[cfg(target_os = "linux")]
    fn a_full_disk_is_told_once_and_tears_no_later_record() {
        use epics_base_rs::runtime::log::{errlog_add_listener, errlog_flush};
        use std::sync::{Arc, Mutex};
        if own_process::rerun_on_loopback() {
            return;
        }
        let said = Arc::new(Mutex::new(String::new()));
        let to = said.clone();
        let _listener = errlog_add_listener(move |line: &str| to.lock().unwrap().push_str(line));
        let limit = |bytes: libc::rlim_t| {
            let limit = libc::rlimit {
                rlim_cur: bytes,
                rlim_max: libc::RLIM_INFINITY,
            };
            // SAFETY: `limit` outlives the call; SIG_IGN is a valid handler.
            unsafe {
                libc::signal(libc::SIGXFSZ, libc::SIG_IGN);
                assert_eq!(libc::setrlimit(libc::RLIMIT_FSIZE, &limit), 0);
            }
        };
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("log");
        let mut log = LogFile::open("test log", &path).unwrap();
        limit(6);
        log.append("one").unwrap();
        assert!(log.append("two").is_err(), "2 of its 4 bytes fit");
        assert!(log.append("three").is_err());
        limit(libc::RLIM_INFINITY);
        log.append("four").unwrap();
        log.append("five").unwrap();
        assert_eq!(read(&path), "one\ntw\nfour\nfive\n");

        errlog_flush();
        let named = format!("test log {}", path.display());
        assert_eq!(
            *said.lock().unwrap(),
            format!(
                "{named}: File too large (os error 27); records are lost\n\
                 {named}: written again, 2 records lost\n"
            )
        );
    }
}
