//! PVA Status type (operation result code).
//!
//! Wire encoding (pvxs `pvaproto.h::to_wire(Status)`):
//!
//! ```text
//! type byte:
//!   0xFF → OK with no message ("OK_NO_MSG")
//!   0x00 → OK    + message + stack
//!   0x01 → WARN  + message + stack
//!   0x02 → ERROR + message + stack
//!   0x03 → FATAL + message + stack
//! ```
//!
//! When the type byte is anything except `0xFF`, the next two PVA strings
//! are the human-readable message and a (possibly empty) stack trace.

use std::io::Cursor;

use super::buffer::{ByteOrder, DecodeError, ReadExt, WriteExt};
use super::string::{decode_string, encode_string_into};

/// Severity / kind of a `Status`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum StatusKind {
    Ok = 0,
    Warning = 1,
    Error = 2,
    Fatal = 3,
}

impl StatusKind {
    pub fn from_byte(b: u8) -> Option<Self> {
        Some(match b {
            0 => Self::Ok,
            1 => Self::Warning,
            2 => Self::Error,
            3 => Self::Fatal,
            _ => return None,
        })
    }
}

/// Result of a PVA operation.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Status {
    /// Bare OK — wire byte `0xFF`, no message.
    OkNoMsg,
    /// OK / Warning / Error / Fatal carrying message + stack trace strings.
    Detailed {
        kind: StatusKind,
        message: String,
        stack: String,
    },
}

impl Status {
    pub fn ok() -> Self {
        Status::OkNoMsg
    }

    pub fn error<S: Into<String>>(msg: S) -> Self {
        Status::Detailed {
            kind: StatusKind::Error,
            message: msg.into(),
            stack: String::new(),
        }
    }

    pub fn warning<S: Into<String>>(msg: S) -> Self {
        Status::Detailed {
            kind: StatusKind::Warning,
            message: msg.into(),
            stack: String::new(),
        }
    }

    pub fn fatal<S: Into<String>>(msg: S) -> Self {
        Status::Detailed {
            kind: StatusKind::Fatal,
            message: msg.into(),
            stack: String::new(),
        }
    }

    /// Build an Error status with a `file:line` source location encoded
    /// into the stack-trace field. Mirrors pvxs commit `e9ce80880d92`
    /// ("decode error response carries remote file:line for the
    /// originator's diagnostic").
    ///
    /// The stack-trace field is the wire's canonical place for free-form
    /// diagnostic context — our helper formats it as
    /// `"<file>:<line>"` (single line) so the receiver's
    /// [`Self::source_location`] parser can round-trip the pair without
    /// guessing at the format.
    pub fn error_with_location<F: AsRef<str>, M: Into<String>>(file: F, line: u32, msg: M) -> Self {
        Status::Detailed {
            kind: StatusKind::Error,
            message: msg.into(),
            stack: format!("{}:{}", file.as_ref(), line),
        }
    }

    /// Extract the `(file, line)` source location embedded in
    /// [`Self::error_with_location`]'s stack field. Returns `None` when
    /// the status carries no stack, or when the stack does not match
    /// the `<file>:<line>` shape (e.g. a multi-frame stack from a peer
    /// that didn't follow the convention).
    pub fn source_location(&self) -> Option<(&str, u32)> {
        let stack = match self {
            Status::Detailed { stack, .. } if !stack.is_empty() => stack.as_str(),
            _ => return None,
        };
        let (file, line) = stack.rsplit_once(':')?;
        let line: u32 = line.parse().ok()?;
        Some((file, line))
    }

    pub fn is_success(&self) -> bool {
        match self {
            Status::OkNoMsg => true,
            Status::Detailed { kind, .. } => matches!(kind, StatusKind::Ok | StatusKind::Warning),
        }
    }

    pub fn message(&self) -> Option<&str> {
        match self {
            Status::OkNoMsg => None,
            Status::Detailed { message, .. } => Some(message.as_str()),
        }
    }

    /// Encode and return a freshly allocated buffer.
    pub fn encode(&self, order: ByteOrder) -> Vec<u8> {
        let mut out = Vec::new();
        self.write_into(order, &mut out);
        out
    }

    /// Append the encoded form to `buf`.
    pub fn write_into(&self, order: ByteOrder, buf: &mut Vec<u8>) {
        match self {
            Status::OkNoMsg => buf.put_u8(0xFF),
            Status::Detailed {
                kind,
                message,
                stack,
            } => {
                buf.put_u8(*kind as u8);
                encode_string_into(message, order, buf);
                encode_string_into(stack, order, buf);
            }
        }
    }

    pub fn decode(cur: &mut Cursor<&[u8]>, order: ByteOrder) -> Result<Self, DecodeError> {
        let kind_byte = cur.get_u8()?;
        if kind_byte == 0xFF {
            return Ok(Status::OkNoMsg);
        }
        // A kind this version does not know fails the operation, not the
        // stream (pvxs `pvaproto.h:469-471`).
        let kind = StatusKind::from_byte(kind_byte).unwrap_or(StatusKind::Fatal);
        let message = decode_string(cur, order)?.unwrap_or_default();
        let stack = decode_string(cur, order)?.unwrap_or_default();
        Ok(Status::Detailed {
            kind,
            message,
            stack,
        })
    }
}

impl std::fmt::Display for Status {
    /// Human rendering for logs. This is NOT how a Status crosses the wire —
    /// it crosses as itself, through [`Status::write_into`]. A proxy that
    /// renders an upstream Status to text and re-wraps it (`{:?}`, `to_string`)
    /// destroys the kind and the stack; see `OpError::remote`.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Status::OkNoMsg => f.write_str("OK"),
            Status::Detailed {
                kind,
                message,
                stack,
            } => {
                write!(f, "{kind:?}: {message}")?;
                if !stack.is_empty() {
                    write!(f, " [{stack}]")?;
                }
                Ok(())
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ok_no_msg_is_single_byte() {
        let buf = Status::ok().encode(ByteOrder::Little);
        assert_eq!(buf, vec![0xFF]);
        let mut cur = Cursor::new(buf.as_slice());
        assert_eq!(
            Status::decode(&mut cur, ByteOrder::Little).unwrap(),
            Status::OkNoMsg
        );
    }

    #[test]
    fn error_round_trip() {
        let s = Status::error("bad request");
        let buf = s.encode(ByteOrder::Little);
        // type=0x02, "bad request" (size 0x0B + 11 bytes), empty stack (0x00)
        assert_eq!(buf[0], 0x02);
        assert_eq!(buf[1] as usize, "bad request".len());
        let mut cur = Cursor::new(buf.as_slice());
        assert_eq!(Status::decode(&mut cur, ByteOrder::Little).unwrap(), s);
    }

    /// pvxs `e9ce80880d92`: error_with_location embeds `<file>:<line>`
    /// in the stack field; source_location parses it back. Round-trips
    /// through encode/decode unchanged.
    #[test]
    fn error_with_location_round_trip() {
        let s = Status::error_with_location("src/server.rs", 1234, "decode failed");
        let buf = s.encode(ByteOrder::Little);
        let mut cur = Cursor::new(buf.as_slice());
        let decoded = Status::decode(&mut cur, ByteOrder::Little).unwrap();
        assert_eq!(decoded, s);
        let (file, line) = decoded.source_location().expect("location parses");
        assert_eq!(file, "src/server.rs");
        assert_eq!(line, 1234);
    }

    /// `source_location` returns None for plain errors and OK statuses.
    #[test]
    fn source_location_returns_none_when_no_stack() {
        assert!(Status::ok().source_location().is_none());
        assert!(Status::error("plain error").source_location().is_none());
    }

    /// File path with a colon (e.g. C:\path\file.rs on Windows) — the
    /// rsplit_once on the LAST colon keeps the filename intact and
    /// yields the line number from the trailing component.
    #[test]
    fn source_location_handles_paths_with_colon() {
        let s = Status::error_with_location(r"C:\src\foo.rs", 42, "boom");
        let (file, line) = s.source_location().unwrap();
        assert_eq!(file, r"C:\src\foo.rs");
        assert_eq!(line, 42);
    }

    /// Malformed stack (no colon, or non-numeric trailing component)
    /// is not a panic — source_location returns None.
    #[test]
    fn source_location_rejects_malformed_stack() {
        let mut s = Status::error("oops");
        if let Status::Detailed { stack, .. } = &mut s {
            *stack = "no colon here".into();
        }
        assert!(s.source_location().is_none());

        let mut s2 = Status::error("oops");
        if let Status::Detailed { stack, .. } = &mut s2 {
            *stack = "file.rs:not_a_number".into();
        }
        assert!(s2.source_location().is_none());
    }

    #[test]
    fn matches_reference_layout() {
        // pvAccess wire: encode_status_error("oops", false) yields:
        //   [0x02, 0x04, b'o', b'o', b'p', b's', 0x00]
        let s = Status::error("oops");
        assert_eq!(
            s.encode(ByteOrder::Little),
            vec![0x02, 0x04, b'o', b'o', b'p', b's', 0x00]
        );
    }

    #[test]
    fn an_unknown_kind_is_fatal_and_read_to_its_end() {
        for kind in [0x04, 0x7F, 0xFE] {
            let mut buf = Status::error_with_location("a.rs", 7, "why").encode(ByteOrder::Little);
            buf[0] = kind;
            let end = buf.len() as u64;
            buf.extend_from_slice(b"rest");
            let mut cur = Cursor::new(buf.as_slice());
            let got = Status::decode(&mut cur, ByteOrder::Little).unwrap();
            assert_eq!(cur.position(), end, "kind {kind:#04x}");
            assert_eq!(
                got,
                Status::Detailed {
                    kind: StatusKind::Fatal,
                    message: "why".into(),
                    stack: "a.rs:7".into(),
                }
            );
        }
    }

    #[test]
    fn is_success_classification() {
        assert!(Status::ok().is_success());
        assert!(Status::warning("careful").is_success());
        assert!(!Status::error("nope").is_success());
        assert!(!Status::fatal("dead").is_success());
    }
}
