//! A test program without the `install_loopback_env` hook reads the shell's
//! EPICS network settings, or broadcasts to the LAN by default, and nothing
//! else would say so.

use std::path::{Path, PathBuf};
use std::process::Command;

const LIB_KINDS: [&str; 6] = ["lib", "rlib", "dylib", "cdylib", "staticlib", "proc-macro"];

#[test]
fn every_target_with_a_test_installs_the_loopback_env_in_its_root() {
    let out = Command::new(env!("CARGO"))
        .args([
            "metadata",
            "--no-deps",
            "--offline",
            "--format-version",
            "1",
        ])
        .current_dir(env!("CARGO_MANIFEST_DIR"))
        .output()
        .expect("run cargo metadata");
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    let metadata: serde_json::Value = serde_json::from_slice(&out.stdout).unwrap();
    let mut missing = Vec::new();
    let mut checked = 0;
    for package in metadata["packages"].as_array().unwrap() {
        let targets: Vec<Target> = package["targets"]
            .as_array()
            .unwrap()
            .iter()
            .filter_map(Target::of)
            .collect();
        for target in &targets {
            if !target.tested || !target.has_a_test(&targets) {
                continue;
            }
            checked += 1;
            if !installs_the_loopback_env(&target.root) {
                missing.push(format!("{} {}", package["name"], target.root.display()));
            }
        }
    }
    assert!(checked > 100, "only {checked} test programs found");
    assert!(
        missing.is_empty(),
        "these roots lack the hook every test program carries:\n\
         #[cfg(test)]\n#[ctor::ctor(unsafe)]\nfn loopback_env() {{\n    \
         unsafe {{ own_process::install_loopback_env() }}\n}}\n{missing:#?}"
    );
}

#[derive(PartialEq)]
enum Kind {
    Lib,
    Bin,
    Test,
}

struct Target {
    kind: Kind,
    tested: bool,
    root: PathBuf,
}

impl Target {
    /// The lib, bin and test targets: benches, examples and build scripts
    /// are no test program `cargo test` runs by default.
    fn of(target: &serde_json::Value) -> Option<Self> {
        let kinds: Vec<&str> = target["kind"]
            .as_array()?
            .iter()
            .filter_map(|kind| kind.as_str())
            .collect();
        let kind = if kinds.contains(&"test") {
            Kind::Test
        } else if kinds.contains(&"bin") {
            Kind::Bin
        } else if kinds.iter().any(|kind| LIB_KINDS.contains(kind)) {
            Kind::Lib
        } else {
            return None;
        };
        Some(Self {
            kind,
            tested: target["test"].as_bool()?,
            root: PathBuf::from(target["src_path"].as_str()?),
        })
    }

    /// Where the target's modules live: beside a `lib.rs`, `main.rs` or
    /// `mod.rs` root, otherwise in the directory named after the root file.
    fn module_dir(&self) -> PathBuf {
        let file = self.root.file_name().and_then(|f| f.to_str());
        if matches!(file, Some("lib.rs" | "main.rs" | "mod.rs")) {
            self.root.parent().unwrap().to_path_buf()
        } else {
            self.root.with_extension("")
        }
    }

    /// A `[[test]]` is a test program by definition; a lib or bin is one when
    /// a file of its module tree carries a test attribute.
    fn has_a_test(&self, package: &[Target]) -> bool {
        if self.kind == Kind::Test {
            return true;
        }
        let dir = self.module_dir();
        let shares_the_lib_dir = self.kind == Kind::Bin
            && package
                .iter()
                .any(|t| t.kind == Kind::Lib && t.module_dir() == dir);
        let mut files = vec![self.root.clone()];
        if !shares_the_lib_dir {
            let others: Vec<_> = package.iter().filter(|t| t.root != self.root).collect();
            let inner: Vec<PathBuf> = others
                .iter()
                .map(|t| t.module_dir())
                .filter(|d| *d != dir && d.starts_with(&dir))
                .collect();
            let roots: Vec<&Path> = others.iter().map(|t| t.root.as_path()).collect();
            rust_files(&dir, &inner, &roots, &mut files);
        }
        files.iter().any(|file| {
            std::fs::read_to_string(file).is_ok_and(|text| text.lines().any(is_a_test_attribute))
        })
    }
}

fn rust_files(dir: &Path, skip: &[PathBuf], roots: &[&Path], into: &mut Vec<PathBuf>) {
    if skip.iter().any(|s| s == dir) {
        return;
    }
    let Ok(entries) = std::fs::read_dir(dir) else {
        return;
    };
    for entry in entries.flatten() {
        let path = entry.path();
        if path.is_dir() {
            rust_files(&path, skip, roots, into);
        } else if path.extension().is_some_and(|e| e == "rs") && !roots.contains(&path.as_path()) {
            into.push(path);
        }
    }
}

/// `#[test]`, `#[tokio::test(..)]`, `#[epics_macros_rs::epics_test]`,
/// `#[test_case(..)]`: an attribute whose path ends in one of those names.
fn is_a_test_attribute(line: &str) -> bool {
    let Some(rest) = line.trim_start().strip_prefix("#[") else {
        return false;
    };
    let end = rest
        .find(|c: char| !(c.is_alphanumeric() || c == '_' || c == ':'))
        .unwrap_or(rest.len());
    let name = rest[..end].rsplit("::").next().unwrap_or_default();
    matches!(name, "test" | "epics_test" | "test_case")
}

fn installs_the_loopback_env(root: &Path) -> bool {
    let text = std::fs::read_to_string(root).unwrap_or_default();
    let mut lines = text.lines().map(str::trim);
    lines.any(|line| line == "#[ctor::ctor(unsafe)]")
        && lines.any(|line| !line.starts_with("//") && line.contains("install_loopback_env()"))
}

#[cfg(test)]
#[ctor::ctor(unsafe)]
fn loopback_env() {
    unsafe { own_process::install_loopback_env() }
}
