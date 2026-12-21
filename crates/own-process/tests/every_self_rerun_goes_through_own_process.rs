//! A test that runs its own binary again for one test, by hand, takes the
//! child's exit status as its verdict, and libtest exits 0 when the name it
//! was given matches no test: a test renamed away from it passes unrun.

use std::path::{Path, PathBuf};

/// What starts a test binary again for one of its tests: libtest's filter
/// flag, or the test binary as the program of a command.
const RERUN: [&str; 2] = ["\"--exact\"", "Command::new(std::env::current_exe("];

/// What a parent writes to take libtest's own lines out of a child's
/// stdout, which `Child::output` and `Running::stdout` give without them.
const LIBTEST_LINES: [&str; 3] = [" ... \"", "\"running 1 test", "\"test result"];

#[test]
fn no_test_outside_own_process_runs_its_binary_again_by_hand() {
    let by_hand = lines_outside_own_process(&RERUN);
    assert!(
        by_hand.is_empty(),
        "run these through own_process::Child or rerun_with_env, whose \
         child proves it ran the test by calling own_process::is_child:\n{by_hand:#?}"
    );
}

#[test]
fn no_parent_outside_own_process_parses_libtest_s_lines() {
    let by_hand = lines_outside_own_process(&LIBTEST_LINES);
    assert!(
        by_hand.is_empty(),
        "own_process::Child::output and Running::stdout already leave out \
         what libtest writes around the test:\n{by_hand:#?}"
    );
}

/// `file:line` of every code line outside own-process that holds one of
/// `patterns`.
fn lines_outside_own_process(patterns: &[&str]) -> Vec<String> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let own = Path::new(env!("CARGO_MANIFEST_DIR"))
        .canonicalize()
        .unwrap();
    let mut files = Vec::new();
    for dir in ["crates", "examples", "tools"] {
        rust_files(&root.join(dir), &mut files);
    }
    assert!(files.len() > 1000, "only {} sources found", files.len());
    let mut hits = Vec::new();
    for file in files {
        if file.canonicalize().unwrap().starts_with(&own) {
            continue;
        }
        let text = std::fs::read_to_string(&file).unwrap();
        for (n, line) in text.lines().enumerate() {
            let code = line.trim_start();
            if !code.starts_with("//") && patterns.iter().any(|p| code.contains(p)) {
                hits.push(format!("{}:{}", file.display(), n + 1));
            }
        }
    }
    hits
}

fn rust_files(dir: &Path, out: &mut Vec<PathBuf>) {
    let Ok(entries) = std::fs::read_dir(dir) else {
        return;
    };
    for entry in entries.map(Result::unwrap) {
        let path = entry.path();
        let name = entry.file_name();
        if entry.file_type().unwrap().is_dir() {
            if name != "target" && !name.to_string_lossy().starts_with('.') {
                rust_files(&path, out);
            }
        } else if path.extension().is_some_and(|ext| ext == "rs") {
            out.push(path);
        }
    }
}

#[cfg(test)]
#[ctor::ctor(unsafe)]
fn loopback_env() {
    unsafe { own_process::install_loopback_env() }
}
