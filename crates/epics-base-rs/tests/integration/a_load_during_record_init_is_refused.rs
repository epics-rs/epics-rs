//! `iocInit` gives every record its lock set from the links there are, ahead
//! of the first `init_record` (`iocInit.c:178-179`), so a load a device runs
//! from its init, as a StreamDevice protocol's
//! `@init { exec "dbLoadRecords LATER"; }` does, comes too late for its links
//! to join any two sets. C refuses it by `getIocState()`
//! (`dbLexRoutines.c:236`).
//!
//! GROUND TRUTH: a C StreamDevice IOC (EPICS 7.0.10.1-DEV) loading [`DB`]'s
//! `a`, `b` and `s`, `s` with that protocol: the load fails, `a.FLNK` stays
//! empty, there is no record `n`, and each of the three has its own lock set.

use std::collections::HashMap;
use std::sync::{Arc, Mutex, mpsc};

use epics_base_rs::error::CaResult;
use epics_base_rs::runtime::task::BlockingBridge;
use epics_base_rs::server::database::{InitHold, PvDatabase};
use epics_base_rs::server::device_support::{DeviceInitOutcome, DeviceReadOutcome, DeviceSupport};
use epics_base_rs::server::ioc_app::init_hooks::{InitHookState, init_hook_register};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::iocsh::IocShell;
use epics_base_rs::server::iocsh::registry::CommandOutcome;
use epics_base_rs::server::record::{DbLinkType, DevSup, Dset, Record, ScanType};
use epics_base_rs::types::EpicsValue;

const DB: &str = r#"
record(longout, "a") { field(DOL, "3") }
record(longout, "b") { field(DOL, "4") }
record(longout, "c") { field(DOL, "5") }
record(longout, "s") { field(DTYP, "Exec") field(OUT, "@x") }
"#;

/// Loaded from the last init hook ahead of the lock sets.
const EARLY: &str = r#"
record(longout, "e") { field(FLNK, "c") }
"#;

const LATER: &str = r#"
record(longout, "a") { field(FLNK, "b") }
record(longout, "n") { field(FLNK, "b") }
"#;

static EXEC: DevSup = DevSup {
    name: "devLoExec",
    choice: "Exec",
    link_type: DbLinkType::InstIo,
    dset: Dset::new(5, &[2, 3], true),
};

/// Whether a line went well, and what it wrote to the shell's stderr.
type Said = (bool, String);

/// `path` as an unquoted iocsh word, where a backslash escapes.
fn word(path: &std::path::Path) -> String {
    path.display().to_string().replace('\\', "/")
}

struct Shell {
    db: Arc<PvDatabase>,
    bridge: BlockingBridge,
    err: std::path::PathBuf,
}

impl Shell {
    /// Run `lines` on a thread of their own, as `exec`'s run on a callback
    /// thread, and wait for them.
    fn run(self: &Arc<Self>, lines: &[String]) -> Vec<Said> {
        let (tx, rx) = mpsc::channel();
        let (shell, given) = (self.clone(), lines.to_vec());
        std::thread::spawn(move || {
            for line in given {
                let went = IocShell::new(shell.db.clone(), shell.bridge.clone())
                    .iocsh_cmd(format!("{line} 2> {}", word(&shell.err)));
                let ok = matches!(went, Ok(CommandOutcome::Continue));
                tx.send((ok, std::fs::read_to_string(&shell.err).unwrap()))
                    .unwrap();
            }
        });
        let said = |line: &String| {
            rx.recv_timeout(fact_budget::FACT_BUDGET)
                .unwrap_or_else(|_| panic!("`{line}` waits for its caller"))
        };
        lines.iter().map(said).collect()
    }
}

struct Exec {
    shell: Arc<Shell>,
    lines: Vec<String>,
    said: Arc<Mutex<Vec<Said>>>,
}

impl DeviceSupport for Exec {
    fn lends_held(&self) -> bool {
        true
    }
    fn init_held(&mut self, _: &mut InitHold<'_>) -> CaResult<DeviceInitOutcome> {
        *self.said.lock().unwrap() = self.shell.run(&self.lines);
        Ok(DeviceInitOutcome::ok())
    }
    fn read(&mut self, _: &mut dyn Record) -> CaResult<DeviceReadOutcome> {
        Ok(DeviceReadOutcome::ok())
    }
    fn write(&mut self, _: &mut dyn Record) -> CaResult<()> {
        Ok(())
    }
    fn set_record_info(&mut self, _: &str, _: ScanType) {}
    fn dtyp(&self) -> &str {
        "Exec"
    }
}

#[epics_macros_rs::epics_test]
async fn a_load_from_a_device_s_init_is_refused_and_one_from_a_hook_before_is_not() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let dir = tempfile::tempdir().unwrap();
    let file = |name: &str, text: &str| {
        let path = dir.path().join(name);
        std::fs::write(&path, text).unwrap();
        word(&path)
    };
    let (early, later) = (file("early.db", EARLY), file("later.db", LATER));
    let shell = Arc::new(Shell {
        db: Arc::new(PvDatabase::new()),
        bridge: BlockingBridge::capture(),
        err: dir.path().join("err"),
    });
    let taken = Arc::new(Mutex::new(Vec::new()));
    let (hook_shell, hook_said) = (shell.clone(), taken.clone());
    init_hook_register(Arc::new(move |state| {
        if state == InitHookState::AfterInitDevSup {
            *hook_said.lock().unwrap() = hook_shell.run(&[format!("dbLoadRecords {early}")]);
        }
    }));
    let refused = Arc::new(Mutex::new(Vec::new()));
    let (exec_shell, exec_said) = (shell.clone(), refused.clone());
    let lines = vec![
        format!("dbLoadRecords {later}"),
        "dbCreateRecord pdbbase longout n".to_string(),
    ];
    let ioc = IocBuilder::new()
        .with_database(shell.db.clone())
        .register_device_support("longout", &EXEC, move || {
            Box::new(Exec {
                shell: exec_shell.clone(),
                lines: lines.clone(),
                said: exec_said.clone(),
            })
        })
        .db_string(DB, &HashMap::new())
        .unwrap()
        .build_ioc()
        .await;
    drop(ioc.unwrap());

    assert_eq!(*taken.lock().unwrap(), [(true, String::new())]);
    let created = "33554463 IOC already initialized - No new records can be added\n";
    assert_eq!(
        *refused.lock().unwrap(),
        [(false, String::new()), (false, created.to_string())]
    );
    assert!(shell.db.get_record("n").is_none());
    assert_eq!(
        shell.db.get_pv("a.FLNK").unwrap(),
        EpicsValue::String("".into())
    );
    let mut sets: Vec<Vec<String>> = shell
        .db
        .lock_set_report()
        .active
        .iter()
        .map(|set| set.members.iter().map(|name| name.to_string()).collect())
        .collect();
    sets.iter_mut().for_each(|set| set.sort());
    sets.sort();
    assert_eq!(sets, [vec!["a"], vec!["b"], vec!["c", "e"], vec!["s"]]);
}
