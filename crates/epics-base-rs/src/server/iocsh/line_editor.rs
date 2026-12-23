//! The process's one line editor. What it has read ahead of the line it gave
//! is for whichever shell reads next, as from C's one `stdin`.

use std::collections::VecDeque;
use std::sync::{Mutex, MutexGuard, OnceLock};

use rustyline::config::Configurer;
use rustyline::error::ReadlineError;
use rustyline::history::DefaultHistory;

use super::completion::IocshCompleter;

pub(super) struct LineEditor {
    editor: rustyline::Editor<IocshCompleter, DefaultHistory>,
    /// Lines read and not yet given: a terminal marks a paste as one, and the
    /// editor gives all of it at one Enter.
    pasted: VecDeque<String>,
}

static EDITOR: OnceLock<Mutex<LineEditor>> = OnceLock::new();

/// The editor, for a shell that opens: C's `osdReadlineBegin`.
pub(super) fn open(history_size: usize) -> Result<&'static Mutex<LineEditor>, String> {
    let editor = match EDITOR.get() {
        Some(editor) => editor,
        None => {
            let new = LineEditor::new()?;
            EDITOR.get_or_init(|| Mutex::new(new))
        }
    };
    lock(editor)
        .editor
        .set_max_history_size(history_size)
        .map_err(|e| format!("invalid rustyline history config: {e}"))?;
    Ok(editor)
}

pub(super) fn lock(editor: &Mutex<LineEditor>) -> MutexGuard<'_, LineEditor> {
    editor.lock().unwrap_or_else(|e| e.into_inner())
}

impl LineEditor {
    fn new() -> Result<Self, String> {
        let config = rustyline::Config::builder()
            // GNU readline's `rl_complete` — the function C binds TAB to
            // (`iocsh.cpp:640`) — inserts the common prefix and lists the
            // alternatives on a second TAB. That is rustyline's `List`,
            // not its `Circular` default.
            .completion_type(rustyline::CompletionType::List)
            .build();
        Ok(Self {
            editor: rustyline::Editor::with_config(config)
                .map_err(|e| format!("failed to initialize readline: {e}"))?,
            pasted: VecDeque::new(),
        })
    }

    pub(super) fn next_pasted(&mut self) -> Option<String> {
        self.pasted.pop_front()
    }

    /// Its error drops what it has read ahead, which may end inside a line.
    pub(super) fn read(
        &mut self,
        prompt: &impl rustyline::Prompt,
        completer: IocshCompleter,
    ) -> Result<String, ReadlineError> {
        self.editor.set_helper(Some(completer));
        let read = self.editor.readline(prompt);
        // It holds the shell's database.
        self.editor.set_helper(None);
        self.pasted.extend(read?.split('\n').map(str::to_owned));
        Ok(self.next_pasted().unwrap_or_default())
    }

    pub(super) fn remember(&mut self, line: &str) {
        let _ = self.editor.add_history_entry(line);
    }
}
