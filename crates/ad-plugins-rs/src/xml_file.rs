//! The file input every XML file C opens by name goes through
//! (`xmlReadFile`, `xmlParseFile`, `xmlReaderForFile`). ADSupport's libxml2
//! 2.9.4 defines HAVE_ZLIB_H on Linux (ADSupport fe23754
//! `os/Linux/config_64.h:267`), so its gzip input, registered last and tried
//! first (`xmlIO.c:2327-2330`, `:2641-2650`), opens the file with zlib's
//! `gzopen` (`:1198`).

use std::io::{self, Read};
use std::path::Path;

const GZIP_MAGIC: [u8; 2] = [0x1f, 0x8b];

/// The bytes zlib 1.2.8 `gzread` gives for the file at `path` (`gzread.c`
/// `gz_look`, `gz_decomp`): a file that does not start with the gzip magic
/// as it is; otherwise each gzip member in turn up to the first bytes that
/// do not start one, a truncated member up to where it ends.
pub(crate) fn read(path: impl AsRef<Path>) -> io::Result<Vec<u8>> {
    let raw = std::fs::read(path)?;
    if !raw.starts_with(&GZIP_MAGIC) {
        return Ok(raw);
    }
    let mut xml = Vec::new();
    let mut rest = raw.as_slice();
    while rest.starts_with(&GZIP_MAGIC) {
        let mut member = flate2::bufread::GzDecoder::new(rest);
        match member.read_to_end(&mut xml) {
            Ok(_) => rest = member.into_inner(),
            Err(e) if e.kind() == io::ErrorKind::UnexpectedEof => break,
            Err(e) => return Err(e),
        }
    }
    Ok(xml)
}

#[cfg(test)]
mod tests {
    use std::io::Write;

    use super::read;

    fn gz(text: &[u8]) -> Vec<u8> {
        let mut e = flate2::write::GzEncoder::new(Vec::new(), flate2::Compression::default());
        e.write_all(text).unwrap();
        e.finish().unwrap()
    }

    fn read_bytes(bytes: &[u8]) -> std::io::Result<Vec<u8>> {
        let file = tempfile::NamedTempFile::new().unwrap();
        std::fs::write(file.path(), bytes).unwrap();
        read(file.path())
    }

    #[test]
    fn a_file_without_the_magic_is_read_as_it_is() {
        for raw in [&b"<a/>"[..], b"", b"\x1f", b"\x1f<a/>", b"\x8b\x1f"] {
            assert_eq!(read_bytes(raw).unwrap(), raw);
        }
    }

    #[test]
    fn members_are_inflated_in_turn() {
        let file = [gz(b"<a>"), gz(b""), gz(b"</a>")].concat();
        assert_eq!(read_bytes(&file).unwrap(), b"<a></a>");
    }

    #[test]
    fn bytes_that_start_no_member_end_the_file() {
        for tail in [&b"junk"[..], b"\x1f", b"\0\0\0\0"] {
            let file = [gz(b"<a/>"), tail.to_vec()].concat();
            assert_eq!(read_bytes(&file).unwrap(), b"<a/>");
        }
    }

    #[test]
    fn a_truncated_member_ends_where_it_is_cut() {
        let member = gz(b"<a/>");
        let no_trailer = &member[..member.len() - 8];
        assert_eq!(read_bytes(no_trailer).unwrap(), b"<a/>");
        assert_eq!(read_bytes(&member[..2]).unwrap(), b"");
        let second_cut = [member.clone(), member[..member.len() - 8].to_vec()].concat();
        assert_eq!(read_bytes(&second_cut).unwrap(), b"<a/><a/>");
    }

    #[test]
    fn a_corrupt_member_fails_the_read() {
        let mut member = gz(b"<a/>");
        let crc = member.len() - 8;
        member[crc] ^= 0xff;
        assert!(read_bytes(&member).is_err());
    }
}
