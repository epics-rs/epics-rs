//! The lines a thread hands to errlog's worker instead of writing them.

/// The stream a [`LogLine`] goes to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum LogStream {
    /// Whatever [`errlog_set_console`](super::errlog_set_console) names.
    Console,
    Stderr,
    Stdout,
}

pub(super) struct LogLine {
    /// How many errlog messages were admitted before it, which it follows.
    pub(super) after: u64,
    pub(super) to: LogStream,
    pub(super) text: Box<[u8]>,
}

/// Lines no errlog listener hears, kept apart from C's arena: they neither
/// take room from an errlog message nor are cut at its size.
#[derive(Default)]
pub(super) struct LogLines {
    pub(super) lines: Vec<LogLine>,
    bytes: usize,
    /// Refused lines per [`LogStream`]. Not zero only while `lines` holds some.
    lost: [usize; 3],
}

impl LogLines {
    pub(super) const MAX_BYTES: usize = 1 << 20;

    /// Whether the line was taken. A stream that has lost one loses the rest
    /// until the worker takes these lines, so that its count stands exactly
    /// where the missing lines were.
    pub(super) fn push(&mut self, line: LogLine) -> bool {
        if !self.takes(line.to, line.text.len()) {
            self.lost[line.to as usize] += 1;
            return false;
        }
        self.bytes += Self::cost(line.text.len());
        self.lines.push(line);
        true
    }

    pub(super) fn takes(&self, to: LogStream, len: usize) -> bool {
        let has_room = self.lines.is_empty() || self.bytes + Self::cost(len) <= Self::MAX_BYTES;
        has_room && self.lost[to as usize] == 0
    }

    fn cost(len: usize) -> usize {
        std::mem::size_of::<LogLine>() + len
    }

    pub(super) fn lost(&self, to: LogStream) -> usize {
        self.lost[to as usize]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn line(to: LogStream, len: usize) -> LogLine {
        LogLine {
            after: 0,
            to,
            text: vec![b'x'; len].into(),
        }
    }

    #[test]
    fn a_line_longer_than_the_bound_is_taken_when_no_other_waits() {
        let mut q = LogLines::default();
        assert!(q.push(line(LogStream::Console, LogLines::MAX_BYTES + 1)));
        assert!(!q.push(line(LogStream::Console, 1)));
        assert_eq!(q.lost(LogStream::Console), 1);
    }

    #[test]
    fn no_line_follows_a_lost_one_of_its_stream() {
        let mut q = LogLines::default();
        assert!(q.push(line(LogStream::Console, LogLines::MAX_BYTES / 2)));
        assert!(!q.push(line(LogStream::Console, LogLines::MAX_BYTES / 2)));
        assert!(!q.push(line(LogStream::Console, 1)), "it would fit");
        assert!(q.push(line(LogStream::Stdout, 1)), "another stream");
        assert_eq!(q.lost(LogStream::Console), 2);
        assert_eq!(q.lost(LogStream::Stdout), 0);
        assert_eq!(q.lines.len(), 2);
    }
}
