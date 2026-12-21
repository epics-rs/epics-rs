//! A test that runs its own binary again for one test, by hand, takes the
//! child's exit status as its verdict, and libtest exits 0 when the name it
//! was given matches no test: a test renamed away from it passes unrun.

use std::path::{Path, PathBuf};

/// What starts a test binary again for one of its tests: libtest's filter
/// flag, or the test binary as the program of a command.
const RERUN: [&str; 2] = ["\"--exact\"", "Command::new(std::env::current_exe("];

#[test]
fn no_test_outside_own_process_runs_its_binary_again_by_hand() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let own = Path::new(env!("CARGO_MANIFEST_DIR"))
        .canonicalize()
        .unwrap();
    let mut files = Vec::new();
    for dir in ["crates", "examples", "tools"] {
        rust_files(&root.join(dir), &mut files);
    }
    assert!(files.len() > 1000, "only {} sources found", files.len());
    let mut by_hand = Vec::new();
    for file in files {
        if file.canonicalize().unwrap().starts_with(&own) {
            continue;
        }
        let text = std::fs::read_to_string(&file).unwrap();
        for (n, line) in text.lines().enumerate() {
            let code = line.trim_start();
            if !code.starts_with("//") && RERUN.iter().any(|r| code.contains(r)) {
                by_hand.push(format!("{}:{}", file.display(), n + 1));
            }
        }
    }
    assert!(
        by_hand.is_empty(),
        "run these through own_process::Child or rerun_with_env, whose \
         child proves it ran the test by calling own_process::is_child:\n{by_hand:#?}"
    );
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
