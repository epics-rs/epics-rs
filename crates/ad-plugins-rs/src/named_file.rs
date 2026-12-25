//! Reads of the files a PV names, whatever the name leads to.

use std::fs::File;
use std::io::{self, Read};
use std::path::Path;

/// Above every file these PVs are meant for: a bad pixel file naming each
/// pixel of a 4096 x 4096 sensor takes 779 MB, and a million positions on ten
/// axes 293 MB.
pub(crate) const LIMIT: u64 = 1 << 30;

/// Opens `path` if it is a regular file. The open of a FIFO waits for a
/// writer, a terminal's read for its user, and `/dev/zero` never ends.
pub(crate) fn open(path: &Path) -> io::Result<File> {
    if !std::fs::metadata(path)?.is_file() {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "not a regular file",
        ));
    }
    #[cfg(test)]
    crate::test_util::opening(path);
    File::open(path)
}

/// All of `file`, up to [`LIMIT`] bytes.
pub(crate) fn read(file: File) -> io::Result<Vec<u8>> {
    check(file.metadata()?.len(), LIMIT)?;
    let mut bytes = Vec::new();
    read_to_limit(file, LIMIT, &mut bytes)?;
    Ok(bytes)
}

/// [`read`] as text, without the byte order mark it may begin with. Not for
/// XML, whose parser takes the encoding from the mark.
pub(crate) fn read_text(file: File) -> io::Result<String> {
    let mut text = String::from_utf8(read(file)?)
        .map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e.utf8_error()))?;
    if text.starts_with('\u{FEFF}') {
        text.remove(0);
    }
    Ok(text)
}

/// Appends what `from` holds to `out`, up to `limit` bytes in `out`.
pub(crate) fn read_to_limit(from: impl Read, limit: u64, out: &mut Vec<u8>) -> io::Result<()> {
    let room = (limit + 1).saturating_sub(out.len() as u64);
    from.take(room).read_to_end(out)?;
    check(out.len() as u64, limit)
}

fn check(len: u64, limit: u64) -> io::Result<()> {
    if len > limit {
        return Err(io::Error::new(
            io::ErrorKind::FileTooLarge,
            format!("longer than {limit} bytes"),
        ));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_read_ends_at_its_limit() {
        for (before, held, fits) in [(0, 8, true), (0, 9, false), (5, 3, true), (5, 4, false)] {
            let mut out = vec![1; before];
            let read = read_to_limit(io::repeat(2).take(held), 8, &mut out);
            assert_eq!(read.is_ok(), fits, "{before} + {held}");
            assert_eq!(out.len(), before + held as usize);
        }
        let mut out = Vec::new();
        let endless = read_to_limit(io::repeat(0), 8, &mut out).unwrap_err();
        assert_eq!(endless.kind(), io::ErrorKind::FileTooLarge);
        assert_eq!(out.len(), 9);
    }

    #[test]
    fn a_file_longer_than_the_limit_is_not_read() {
        let file = tempfile::tempfile().unwrap();
        file.set_len(LIMIT + 1).unwrap();
        let mut left = file.try_clone().unwrap();
        assert_eq!(read(file).unwrap_err().kind(), io::ErrorKind::FileTooLarge);
        assert_eq!(io::Seek::stream_position(&mut left).unwrap(), 0);
    }
}
