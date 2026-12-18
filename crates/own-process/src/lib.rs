//! A test whose subject reads the process environment gets that environment
//! in a process of its own, never in one another test shares.
//!
//! C reads `EPICS_CAS_*` once per IOC process (`rsrv/caservertask.c:491-535`),
//! and the server here reads them from the process environment too. A test
//! that sets one with `set_var` changes it for every later test in its
//! process: under `cargo test`, which runs a whole binary in one process, the
//! subscription cap one test set was still in force for the next test in name
//! order. A restore guard does not close that, since parallel tests read the
//! one environment while it is set.
//!
//! [`rerun_with_env`] makes such a test its own process under `cargo test` as
//! under nextest: the test binary runs again for that one test with the
//! variables applied to the child, and the test returns in the parent. The
//! child inherits no `EPICS_*` variable the test does not name, so what the
//! shell exported cannot decide the outcome. A value
//! only the child can know, such as the address of a socket it bound, the
//! child sets with [`set_in_own_process`], which refuses any other process.
//! A helper that changes or counts what every test of a process shares, such
//! as its fds 1 and 2, refuses one with [`assert_alone`].
//!
//! A binary the test spawns reads the environment too, and inherits what the
//! shell exported and any test of the process set. [`command`] starts it with
//! no `EPICS_*` variable but those the test sets on it.
//!
//! Fds 1 and 2 are the process's too. On unix, [`FdRedirect`] points one at
//! another descriptor and [`FdCapture`] at a temp file, each until it drops,
//! and both refuse any process but the child. So is the fd limit:
//! [`NoFdLeft`] holds it where the next descriptor made fails `EMFILE`.

use std::ffi::OsStr;
use std::process::Command;
use std::thread;

#[cfg(unix)]
mod fd;
#[cfg(unix)]
pub use fd::{FdCapture, FdRedirect, NoFdLeft};

/// Set on the child to the name of the one test it runs.
const CHILD: &str = "OWN_PROCESS_TEST";

/// Runs the calling test again, alone, in a child process of the test binary
/// whose environment is this one without any `EPICS_*` variable, with `vars`
/// applied: `Some(value)` sets a variable, `None` removes it. A test that
/// reads an `EPICS_*` variable from the shell names it in
/// [`rerun_inheriting`]. Returns `true` in the parent once the child
/// passed, and `false` in the child, where the test goes on with its body.
/// Panics with the child's output when it failed or ran no test.
///
/// Call it first, on the test's own thread: libtest names that thread after
/// the test, and the name is what the child is filtered by.
#[must_use = "the test returns when this is true: its body already ran in the child"]
pub fn rerun_with_env<'a, V>(vars: &[(&str, V)]) -> bool
where
    V: Copy + Into<Option<&'a str>>,
{
    rerun(|name| {
        let vars: Vec<_> = vars
            .iter()
            .map(|&(key, value)| (OsStr::new(key), value.into().map(OsStr::new)))
            .collect();
        run_child(name, &vars)
    })
}

/// The EPICS network [`rerun_on_loopback`] gives a test's own process: CA and
/// PVA clients search, and servers bind and beacon, on 127.0.0.1 only, with no
/// automatic address list, so neither the shell's settings nor the default
/// broadcast on every NIC reaches the test.
pub const LOOPBACK: [(&str, &str); 10] = [
    ("EPICS_CA_AUTO_ADDR_LIST", "NO"),
    ("EPICS_CA_ADDR_LIST", "127.0.0.1"),
    ("EPICS_CAS_INTF_ADDR_LIST", "127.0.0.1"),
    ("EPICS_CAS_AUTO_BEACON_ADDR_LIST", "NO"),
    ("EPICS_CAS_BEACON_ADDR_LIST", "127.0.0.1"),
    ("EPICS_PVA_AUTO_ADDR_LIST", "NO"),
    ("EPICS_PVA_ADDR_LIST", "127.0.0.1"),
    ("EPICS_PVAS_INTF_ADDR_LIST", "127.0.0.1"),
    ("EPICS_PVAS_AUTO_BEACON_ADDR_LIST", "NO"),
    ("EPICS_PVAS_BEACON_ADDR_LIST", "127.0.0.1"),
];

/// [`rerun_with_env`] with [`LOOPBACK`].
#[must_use = "the test returns when this is true: its body already ran in the child"]
pub fn rerun_on_loopback() -> bool {
    rerun_with_env(&LOOPBACK)
}

/// [`rerun_with_env`] whose child gets this process's value of each of
/// `names`, and no value where this process has none: the `EPICS_*`
/// variables a test reads from the shell on purpose, such as the path of a
/// C tree.
#[must_use = "the test returns when this is true: its body already ran in the child"]
pub fn rerun_inheriting(names: &[&str]) -> bool {
    rerun(|name| run_inheriting(name, &[], names))
}

/// [`rerun_on_loopback`] whose child also gets this process's value of each of
/// `names`, as [`rerun_inheriting`]'s does.
#[must_use = "the test returns when this is true: its body already ran in the child"]
pub fn rerun_on_loopback_inheriting(names: &[&str]) -> bool {
    rerun(|name| run_inheriting(name, &LOOPBACK, names))
}

fn rerun(run: impl FnOnce(&str) -> Result<(), String>) -> bool {
    if in_own_process() {
        return false;
    }
    let thread = thread::current();
    let name = thread
        .name()
        .expect("libtest runs each test on a thread named after it");
    run(name).unwrap_or_else(|why| panic!("{why}"));
    true
}

/// Sets `key` to `value` in this process, which must be the child
/// [`rerun_with_env`] started for the calling test; any thread of it may
/// call this. Panics in any other process, where the variable would outlive
/// the test.
///
/// # Safety
///
/// No other thread of the process may read the environment meanwhile except
/// through `std::env`, whose lock orders those reads with this write.
pub unsafe fn set_in_own_process(key: impl AsRef<OsStr>, value: impl AsRef<OsStr>) {
    let key = key.as_ref();
    assert!(
        in_own_process(),
        "{} set outside a process of its own: call rerun_with_env first",
        key.display()
    );
    // SAFETY: the caller's.
    unsafe { std::env::set_var(key, value) };
}

/// Panics unless this process is a child [`rerun_with_env`] started, which
/// runs one test and nothing else. `what` names the caller in the message.
pub fn assert_alone(what: &str) {
    assert!(
        in_own_process(),
        "{what} in a process other tests share: call rerun_with_env first"
    );
}

/// A [`Command`] for `program` that inherits no `EPICS_*` variable, nor the
/// mark of a [`rerun_with_env`] child: the child reads only what the caller
/// sets on it.
pub fn command(program: impl AsRef<OsStr>) -> Command {
    let mut cmd = without_epics(program);
    cmd.env_remove(CHILD);
    cmd
}

fn without_epics(program: impl AsRef<OsStr>) -> Command {
    let mut cmd = Command::new(program);
    for (key, _) in std::env::vars_os() {
        if key.as_encoded_bytes().starts_with(b"EPICS_") {
            cmd.env_remove(key);
        }
    }
    cmd
}

/// Whether this process is a child [`rerun_with_env`] started. The child runs
/// that one test alone, so every thread in it is the test's, including one
/// the test spawned. The argument check refuses a process that only
/// inherited [`CHILD`] from one.
fn in_own_process() -> bool {
    let Some(test) = std::env::var_os(CHILD) else {
        return false;
    };
    let mut args = std::env::args_os();
    args.any(|a| a == "--exact") && args.next() == Some(test)
}

fn run_inheriting(name: &str, set: &[(&str, &str)], names: &[&str]) -> Result<(), String> {
    let values: Vec<_> = names.iter().map(std::env::var_os).collect();
    let vars: Vec<_> = set
        .iter()
        .map(|&(key, value)| (OsStr::new(key), Some(OsStr::new(value))))
        .chain(
            names
                .iter()
                .zip(&values)
                .map(|(key, value)| (OsStr::new(*key), value.as_deref())),
        )
        .collect();
    run_child(name, &vars)
}

fn run_child(name: &str, vars: &[(&OsStr, Option<&OsStr>)]) -> Result<(), String> {
    let exe = std::env::current_exe().map_err(|e| format!("the test binary's path: {e}"))?;
    let mut child = without_epics(&exe);
    // `--nocapture`: the parent holds the child's streams already, and a test
    // that reads its own fds 1 and 2 needs `print!` to reach them.
    child
        .args([
            "--exact",
            name,
            "--include-ignored",
            "--test-threads=1",
            "--nocapture",
        ])
        .env(CHILD, name);
    for &(key, value) in vars {
        match value {
            Some(value) => child.env(key, value),
            None => child.env_remove(key),
        };
    }
    let out = child
        .output()
        .map_err(|e| format!("spawn {}: {e}", exe.display()))?;
    let stdout = String::from_utf8_lossy(&out.stdout);
    // libtest exits 0 when the filter matches nothing; the count is what
    // proves the body ran.
    if out.status.success() && stdout.contains("test result: ok. 1 passed;") {
        return Ok(());
    }
    Err(format!(
        "{name} in its own process: {}\n--- stdout\n{stdout}\n--- stderr\n{}",
        out.status,
        String::from_utf8_lossy(&out.stderr)
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    const PROBE: &str = "OWN_PROCESS_PROBE";

    #[test]
    fn only_the_child_sees_what_was_set_and_removed() {
        if rerun_with_env(&[(PROBE, Some("set")), ("PATH", None)]) {
            assert!(
                std::env::var_os(PROBE).is_none(),
                "the parent's env changed"
            );
            return;
        }
        assert_eq!(std::env::var(PROBE).as_deref(), Ok("set"));
        assert!(std::env::var_os("PATH").is_none(), "PATH was not removed");
    }

    #[test]
    fn the_child_sets_what_only_it_knows() {
        if rerun_with_env::<&str>(&[]) {
            assert!(
                std::env::var_os(PROBE).is_none(),
                "the parent's env changed"
            );
            return;
        }
        // SAFETY: no other thread of the child reads the environment.
        unsafe { set_in_own_process(PROBE, "known in the child") };
        assert_eq!(std::env::var(PROBE).as_deref(), Ok("known in the child"));
    }

    #[test]
    fn a_thread_the_child_spawned_sets_too() {
        if rerun_with_env::<&str>(&[]) {
            assert!(
                std::env::var_os(PROBE).is_none(),
                "the parent's env changed"
            );
            return;
        }
        thread::spawn(|| {
            // SAFETY: the test thread waits in `join` and reads nothing.
            unsafe { set_in_own_process(PROBE, "from a spawned thread") };
        })
        .join()
        .expect("a thread of the child may set");
        assert_eq!(std::env::var(PROBE).as_deref(), Ok("from a spawned thread"));
    }

    #[test]
    #[should_panic(expected = "set outside a process of its own")]
    fn a_shared_process_is_refused() {
        // SAFETY: the call panics before it sets anything.
        unsafe { set_in_own_process(PROBE, "leaked") };
    }

    #[test]
    #[should_panic(expected = "probe in a process other tests share")]
    fn a_shared_process_is_not_alone() {
        assert_alone("probe");
    }

    #[test]
    fn the_child_is_alone() {
        if rerun_with_env::<&str>(&[]) {
            return;
        }
        assert_alone("probe");
    }

    #[test]
    fn a_process_that_only_inherited_the_marker_is_refused() {
        let refused = "tests::a_shared_process_is_refused";
        let out = Command::new(std::env::current_exe().unwrap())
            .args([refused, "--test-threads=1"])
            .env(CHILD, refused)
            .output()
            .unwrap();
        let stdout = String::from_utf8_lossy(&out.stdout);
        assert!(
            out.status.success() && stdout.contains(&format!("{refused} - should panic ... ok")),
            "{stdout}"
        );
    }

    /// What [`a_command_inherits_no_epics_variable`] reads from its child.
    #[test]
    fn prints_what_it_inherited() {
        let mut epics: Vec<_> = std::env::vars_os()
            .map(|(key, _)| key)
            .filter(|key| key.as_encoded_bytes().starts_with(b"EPICS_"))
            .collect();
        epics.sort();
        println!("inherited {epics:?} {:?}", std::env::var_os(CHILD));
    }

    #[test]
    fn a_command_inherits_no_epics_variable() {
        if rerun_with_env(&[("EPICS_OWN_PROCESS_PROBE", "exported")]) {
            return;
        }
        let out = command(std::env::current_exe().unwrap())
            .args(["--exact", "tests::prints_what_it_inherited", "--nocapture"])
            .env("EPICS_OWN_PROCESS_SET", "set")
            .output()
            .unwrap();
        let stdout = String::from_utf8_lossy(&out.stdout);
        assert!(
            stdout.contains(r#"inherited ["EPICS_OWN_PROCESS_SET"] None"#),
            "{stdout}"
        );
    }

    /// What [`a_rerun_child_inherits_only_the_epics_variables_it_names`]
    /// runs as its child.
    #[test]
    fn sees_only_the_named_epics_variable() {
        if in_own_process() {
            assert!(std::env::var_os("EPICS_OWN_PROCESS_PROBE").is_none());
            assert_eq!(
                std::env::var("EPICS_OWN_PROCESS_NAMED").as_deref(),
                Ok("exported")
            );
        }
    }

    #[test]
    fn a_rerun_child_inherits_only_the_epics_variables_it_names() {
        if rerun_with_env(&[
            ("EPICS_OWN_PROCESS_PROBE", "exported"),
            ("EPICS_OWN_PROCESS_NAMED", "exported"),
        ]) {
            return;
        }
        run_inheriting(
            "tests::sees_only_the_named_epics_variable",
            &[],
            &["EPICS_OWN_PROCESS_NAMED"],
        )
        .unwrap_or_else(|why| panic!("{why}"));
    }

    /// What [`a_loopback_child_inherits_what_it_names`] runs as its child.
    #[test]
    fn sees_the_loopback_network_and_the_named_variable() {
        if in_own_process() {
            assert_eq!(
                std::env::var("EPICS_CA_ADDR_LIST").as_deref(),
                Ok("127.0.0.1")
            );
            assert_eq!(
                std::env::var("EPICS_OWN_PROCESS_NAMED").as_deref(),
                Ok("exported")
            );
        }
    }

    #[test]
    fn a_loopback_child_inherits_what_it_names() {
        if rerun_with_env(&[("EPICS_OWN_PROCESS_NAMED", "exported")]) {
            return;
        }
        run_inheriting(
            "tests::sees_the_loopback_network_and_the_named_variable",
            &LOOPBACK,
            &["EPICS_OWN_PROCESS_NAMED"],
        )
        .unwrap_or_else(|why| panic!("{why}"));
    }

    #[test]
    fn a_loopback_child_gets_the_loopback_network() {
        if rerun_on_loopback() {
            return;
        }
        for (key, value) in LOOPBACK {
            assert_eq!(std::env::var(key).as_deref(), Ok(value), "{key}");
        }
    }

    /// Passes when run as itself, fails when run as a child.
    #[test]
    fn fails_only_as_a_child() {
        assert!(std::env::var_os(CHILD).is_none(), "the child's own failure");
    }

    #[test]
    fn a_failing_child_is_reported_with_its_output() {
        let why = run_child("tests::fails_only_as_a_child", &[]).unwrap_err();
        assert!(why.contains("the child's own failure"), "{why}");
    }

    #[test]
    fn a_child_that_ran_no_test_is_a_failure() {
        let why = run_child("tests::no_such_test", &[]).unwrap_err();
        assert!(why.contains(" 0 passed;"), "{why}");
    }
}
