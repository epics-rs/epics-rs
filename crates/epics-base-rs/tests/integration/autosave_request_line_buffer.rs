//! C `readReqFile` reads a request file with `fgets(line, BUF_SIZE, ..)`
//! (save_restore.c:3576-3590): a line that does not end in a newline has
//! the rest discarded and is cut at its last comma or space. The C oracle
//! IOC's list for this `s.req` was `A`, `$(P)` and `D`: the include lost
//! its `P=B` past byte 199, and the last line `C`, with no newline, was cut
//! to nothing.

use std::path::PathBuf;

use epics_base_rs::server::autosave::macros::MacroContext;
use epics_base_rs::server::autosave::request::{load_request_file_with_search_paths, pv_names};

#[epics_macros_rs::epics_test]
async fn a_line_without_a_newline_is_cut_at_its_last_separator() {
    let dir = tempfile::tempdir().unwrap();
    let z = "z".repeat(190);
    std::fs::write(
        dir.path().join("s.req"),
        format!("A\nfile t.req Z={z},P=B\nD E\nC"),
    )
    .unwrap();
    std::fs::write(dir.path().join("t.req"), "$(P)\n").unwrap();
    let list = load_request_file_with_search_paths(
        "s.req",
        &[dir.path().to_path_buf()],
        &MacroContext::default(),
    )
    .await
    .unwrap();
    assert_eq!(pv_names(&list.entries), ["A", "$(P)", "D"]);
}

const CHILD: &str = "AUTOSAVE_REQUEST_LINE_BUFFER_DIR";

/// `$CHILD/s.req` read, in the child only.
#[epics_macros_rs::epics_test]
async fn child_read() {
    if !own_process::is_child() {
        return;
    }
    let dir = std::env::var_os(CHILD).map(PathBuf::from).unwrap();
    load_request_file_with_search_paths("s.req", &[dir], &MacroContext::default())
        .await
        .unwrap();
}

/// A name or an include's argument that such a line loses is told with the
/// file and the line; other text is not.
#[test]
fn what_a_line_without_a_newline_loses_is_told() {
    const END: &str = "has no newline at its end";
    let long = |name: &str| format!("A\n{name} {} C D\nE\n", "z".repeat(194 - name.len()));
    for (s_req, said) in [
        (
            "A\nB",
            vec![format!("'s.req' line 2 {END}: 'B' is not read")],
        ),
        (
            "A\nB,C",
            vec![format!("'s.req' line 2 {END}: ',C' is not read")],
        ),
        (
            "file t.req\nA\n",
            vec![format!("'t.req' line 1 {END}: ',Y=2' is not read")],
        ),
        (
            &long("file"),
            vec!["'s.req' line 2 is longer than 198 bytes: 'D' is not read".into()],
        ),
        (&long("B"), vec![]),
        ("A\nB\n", vec![]),
        ("A\nB ", vec![]),
        ("A\nB # note", vec![]),
        ("A\n# note", vec![]),
        ("A\n#", vec![]),
        ("A\n  ", vec![]),
        ("", vec![]),
    ] {
        let dir = tempfile::tempdir().unwrap();
        for (name, text) in [
            ("s.req", s_req),
            ("t.req", "file u.req X=1,Y=2"),
            ("u.req", ""),
        ] {
            std::fs::write(dir.path().join(name), text).unwrap();
        }
        let mut child = own_process::Child::new("autosave_request_line_buffer::child_read");
        child.command().env(CHILD, dir.path());
        let out = child.output();
        assert!(out.status.success(), "{out:?}");
        let folder = format!("{}/", dir.path().display());
        let lines: Vec<String> = String::from_utf8_lossy(&out.stdout)
            .lines()
            .filter_map(|l| l.strip_prefix("save_restore:readReqFile: "))
            .filter(|l| l.contains(" line "))
            .map(|l| l.replace(&folder, ""))
            .collect();
        assert_eq!(lines, said, "{s_req:?}");
    }
}
